// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A fake radio for the SoapySDR source test: a SoapySDR driver ("onairtest") that streams OnAir's synthetic DVB-T2 signal.
// Built as a plugin module; the test points SOAPY_SDR_PLUGIN_PATH at it.
#include "dect2/common/ring.h"
#include "dect2/source/source.h"
#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.h>
#include <SoapySDR/Registry.hpp>
#include <SoapySDR/Time.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>

using namespace dect2;

namespace {
constexpr double kRate = 64e6 / 7.0;

// what the driver was asked to do, for the test (the same process) to read: environment variables ONAIR_TEST_*
void note(const std::string& k, const std::string& v) {
    const std::string name = "ONAIR_TEST_" + k;
#ifdef _WIN32
    _putenv_s(name.c_str(), v.c_str());
#else
    setenv(name.c_str(), v.c_str(), 1);
#endif
}   // the native rate of an 8 MHz channel: the only rate this "radio" offers

// ONAIR_TEST_DEAD_REOPEN_MS=n: a stream started within n ms of the last one ending never sends a sample, as a radio opened the moment another
// handle let go of it can do (the channel scan opening the radio right after the receiver closed it).
// ONAIR_TEST_DEAD_NEXT=1: the next stream is silent however long that took, so a busy computer does not skip the case
std::atomic<long long> gLastEndMs{-1000000000};
long long nowMs() { return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct TestStream {
    unsigned reads = 0;
    IqRing ring{1u << 22};
    std::unique_ptr<IqSource> src;
    bool active = false;
    bool tx = false;   // a transmit stream: writeStream appends the samples to the file named by ONAIR_TEST_TX_FILE (cf32)
};

// ONAIR_TEST_KEEP=1: the radio keeps its settings and its transmit antenna after it is let go of, as a radio that stays powered does; the next
// handle finds them as they were left.
struct TestState {
    std::map<std::string, std::string> settings = {{"direct_samp", "0"}, {"testmode", "false"}, {"biastee", "false"}, {"label", ""}};
    std::map<std::string, std::string> txSettings = {{"tx_amp", "false"}, {"tx_band", "low"}, {"tx_level", "10"}, {"tx_note", ""}};
    std::string txAntenna = "VGA_R";
};
TestState gKept;

// ONAIR_TEST_SILENT=read: the driver cannot read a setting back (it answers with nothing); =all: it lists no values either
bool silent() { return getenv("ONAIR_TEST_SILENT") != nullptr; }
SoapySDR::ArgInfoList listed(SoapySDR::ArgInfoList l) {
    if (const char* v = getenv("ONAIR_TEST_SILENT"); v && !strcmp(v, "all")) for (auto& i : l) i.value.clear();
    return l;
}

class OnAirTestDevice : public SoapySDR::Device {
public:
    OnAirTestDevice() {
        if (!getenv("ONAIR_TEST_KEEP")) return;
        settings_ = gKept.settings; txSettings_ = gKept.txSettings; txAntenna_ = gKept.txAntenna;
    }
    ~OnAirTestDevice() override { if (getenv("ONAIR_TEST_KEEP")) gKept = {settings_, txSettings_, txAntenna_}; }
    std::string getDriverKey() const override { return "onairtest"; }
    std::string getHardwareKey() const override { return "OnAir synthetic radio"; }
    size_t getNumChannels(const int dir) const override {
        if (dir == SOAPY_SDR_RX) return 1;
        if (dir == SOAPY_SDR_TX) {
            if (const char* n = getenv("ONAIR_TEST_NTX")) return (size_t)std::max(0, atoi(n));
            return 1;
        }
        return 0;
    }
    // two receive inputs and three transmit outputs; the one picked is put in ONAIR_TEST_ANTENNA / ONAIR_TEST_TXANTENNA, which the test reads
    std::vector<std::string> listAntennas(const int dir, const size_t) const override {
        if (dir == SOAPY_SDR_TX) return {"VGA_R", "VGA_RGB", "VGA_RG_DIFF"};
        return {"RX1", "RX2"};
    }
    void setAntenna(const int dir, const size_t ch, const std::string& name) override {
        if (dir == SOAPY_SDR_TX) {   // ONAIR_TEST_TXANT_REFUSE=<name>: the driver refuses that output
            if (const char* no = getenv("ONAIR_TEST_TXANT_REFUSE"); no && name == no) throw std::runtime_error("no relay for " + name);
            txAntenna_ = name;
            note("TXANT_STREAM", std::to_string(txStreams_));
            note("TXANTENNA", name);
            note("TXANTCH", std::to_string(ch));
            note("TXANT_N", std::to_string(++txAntWrites_));
            return;
        }
        antenna_ = name;
#ifdef _WIN32
        _putenv_s("ONAIR_TEST_ANTENNA", name.c_str());
#else
        setenv("ONAIR_TEST_ANTENNA", name.c_str(), 1);
#endif
    }
    std::string getAntenna(const int dir, const size_t) const override { return dir == SOAPY_SDR_TX ? txAntenna_ : antenna_; }
    // one gain stage; ONAIR_TEST_TX_STAGES=2: the transmitter has two (TOTAL and PAD, 0 to 20 dB)
    static bool twoStages() { const char* n = getenv("ONAIR_TEST_TX_STAGES"); return n && atoi(n) == 2; }
    std::vector<std::string> listGains(const int dir, const size_t) const override {
        if (dir == SOAPY_SDR_TX && twoStages()) return {"TOTAL", "PAD"};
        return {"TOTAL"};
    }
    bool hasGainMode(const int, const size_t) const override { return true; }
    void setGainMode(const int, const size_t, const bool automatic) override { agc_ = automatic; }
    bool getGainMode(const int, const size_t) const override { return agc_; }
    void setGain(const int dir, const size_t, const double g) override {
        if (dir == SOAPY_SDR_TX) { note("TXGAIN", std::to_string(g)); return; }   // (asked as given: the test checks what OnAir passes on)
        gain_ = std::min(60.0, std::max(0.0, g));
    }
    double getGain(const int, const size_t) const override { return gain_; }
    SoapySDR::Range getGainRange(const int, const size_t) const override { return SoapySDR::Range(0, 60, 1); }
    // a named transmit stage (TOTAL, 0 to 60 dB; any other name is taken too): ONAIR_TEST_TXGAIN_<name> says what OnAir passed on
    void setGain(const int dir, const size_t, const std::string& name, const double g) override {
        if (dir == SOAPY_SDR_TX) { txStageGain_[name] = g; note("TXGAIN_" + name, std::to_string(g)); }
    }
    double getGain(const int dir, const size_t, const std::string& name) const override {
        if (dir != SOAPY_SDR_TX) return 0;
        auto it = txStageGain_.find(name);
        return it == txStageGain_.end() ? 0 : it->second;
    }
    SoapySDR::Range getGainRange(const int dir, const size_t, const std::string& name) const override {
        if (dir == SOAPY_SDR_TX && name == "PAD" && twoStages()) return SoapySDR::Range(0, 20, 1);
        return name == "TOTAL" ? SoapySDR::Range(0, 60, 1) : SoapySDR::Range();
    }
    void setFrequency(const int dir, const size_t ch, const double f, const SoapySDR::Kwargs&) override {
        if (dir == SOAPY_SDR_TX) {   // ONAIR_TEST_TX_MAXFREQ: a radio that cannot tune above that and says so, as a driver does
            if (const char* m = getenv("ONAIR_TEST_TX_MAXFREQ"); m && f > atof(m)) throw std::runtime_error("setFrequency(" + std::to_string(f) + ") out of range: the synthesiser stops at " + m);
            note("TXCH", std::to_string(ch));
            note("TXFREQ", std::to_string((long long)std::llround(f)));
            return;
        }
        freq_ = f; note("FREQ", std::to_string((long long)std::llround(f)));
    }
    double getFrequency(const int, const size_t) const override { return freq_; }
    // a frequency correction ("CORR", what SoapySDR's hasFrequencyCorrection looks for) and driver settings, as SoapyRTLSDR has them
    std::vector<std::string> listFrequencies(const int, const size_t) const override { return {"RF", "CORR"}; }
    void setFrequency(const int, const size_t, const std::string& name, const double f, const SoapySDR::Kwargs&) override {
        if (name == "CORR") { corr_ = f; note("PPM", std::to_string(f)); } else { freq_ = f; note("FREQ", std::to_string((long long)std::llround(f))); }
    }
    double getFrequency(const int, const size_t, const std::string& name) const override { return name == "CORR" ? corr_ : freq_; }
    // clock and time sources, as an Ettus or Lime driver lists them; the pick is noted for the test
    std::vector<std::string> listClockSources() const override { return {"internal", "external"}; }
    void setClockSource(const std::string& s) override { clk_ = s; note("CLOCK", s); }
    std::string getClockSource() const override { return clk_; }
    std::vector<std::string> listTimeSources() const override { return {"internal", "external", "mimo"}; }
    void setTimeSource(const std::string& s) override { tm_ = s; note("TIMESRC", s); }
    std::string getTimeSource() const override { return tm_; }
    SoapySDR::ArgInfoList getSettingInfo() const override {
        SoapySDR::ArgInfo ds;
        ds.key = "direct_samp"; ds.value = "0"; ds.name = "Direct Sampling"; ds.description = "RTL-SDR Direct Sampling Mode";
        ds.type = SoapySDR::ArgInfo::STRING; ds.options = {"0", "1", "2"}; ds.optionNames = {"Off", "I-ADC", "Q-ADC"};
        SoapySDR::ArgInfo tm;
        tm.key = "testmode"; tm.value = "true"; tm.name = "Test Mode"; tm.type = SoapySDR::ArgInfo::BOOL;   // the info says true, the radio has it off
        SoapySDR::ArgInfo bt;
        bt.key = "biastee"; bt.value = "false"; bt.name = "Bias Tee"; bt.type = SoapySDR::ArgInfo::BOOL;
        SoapySDR::ArgInfo txt;
        txt.key = "label"; txt.value = ""; txt.type = SoapySDR::ArgInfo::STRING;   // free text: offered as a text field (RadioSetting::Text)
        return listed({ds, tm, bt, txt});
    }
    std::string readSetting(const std::string& key) const override {
        if (silent()) return {};
        auto it = settings_.find(key);
        return it == settings_.end() ? std::string() : it->second;
    }
    void writeSetting(const std::string& key, const std::string& value) override { settings_[key] = value; note("SET_" + key, value); }
    // transmit settings on the direction-specific SoapySDR calls: a bool, a choice, a numbered one and free text; what OnAir wrote is
    // ONAIR_TEST_TXSET_<key> (and ONAIR_TEST_TXSET_WRITES counts the writes; ONAIR_TEST_TXSET_REFUSE=<key> makes the driver refuse it).
    // The device-wide settings above (direct_samp, testmode, ...) are offered to the transmitter as well, through the device-level calls.
    SoapySDR::ArgInfoList getSettingInfo(const int dir, const size_t) const override {
        if (dir != SOAPY_SDR_TX) return {};
        SoapySDR::ArgInfo bo;
        bo.key = "tx_amp"; bo.value = "false"; bo.name = "TX amplifier"; bo.description = "Turn the transmit amplifier on"; bo.type = SoapySDR::ArgInfo::BOOL;
        SoapySDR::ArgInfo ch;
        ch.key = "tx_band"; ch.value = "low"; ch.name = "TX band"; ch.type = SoapySDR::ArgInfo::STRING;
        ch.options = {"low", "high"}; ch.optionNames = {"Low band", "High band"};
        SoapySDR::ArgInfo lv;
        lv.key = "tx_level"; lv.value = "10"; lv.name = "TX level"; lv.type = SoapySDR::ArgInfo::INT; lv.range = SoapySDR::Range(0, 30, 2);
        SoapySDR::ArgInfo nt;
        nt.key = "tx_note"; nt.value = ""; nt.name = "TX note"; nt.type = SoapySDR::ArgInfo::STRING;
        return listed({bo, ch, lv, nt});
    }
    std::string readSetting(const int dir, const size_t, const std::string& key) const override {
        if (dir != SOAPY_SDR_TX || silent()) return {};
        auto it = txSettings_.find(key);
        return it == txSettings_.end() ? std::string() : it->second;
    }
    void writeSetting(const int dir, const size_t ch, const std::string& key, const std::string& value) override {
        if (dir != SOAPY_SDR_TX) return;
        if (const char* r = getenv("ONAIR_TEST_TXSET_REFUSE"); r && key == r) throw std::runtime_error("the fake transmit setting " + key + " was refused");
        txSettings_[key] = value;
        note("TXSETCH", std::to_string(ch));
        note("TXSET_" + key, value);
        note("TXSET_STREAM", std::to_string(txStreams_));   // the transmit streams open at this write
        static std::map<std::string, int> writes;
        note("TXSET_N_" + key, std::to_string(++writes[key]));
        note("TXSET_WRITES", std::to_string(++txSetWrites));
    }
    SoapySDR::RangeList getFrequencyRange(const int, const size_t) const override { return {SoapySDR::Range(50e6, 2e9)}; }
    void setSampleRate(const int dir, const size_t, const double r) override { if (dir == SOAPY_SDR_TX) { note("TXRATE", std::to_string((long long)std::llround(r))); txRate_ = r; return; }
        rate_ = r;
        if (getenv("ONAIR_TEST_SHARED_CLOCK")) txRate_ = r;   // one sample clock for both sides, as in many transceiver chips
    }
    bool getFullDuplex(const int, const size_t) const override { return getenv("ONAIR_TEST_FULL_DUPLEX") != nullptr; }
    double getSampleRate(const int dir, const size_t) const override { return dir == SOAPY_SDR_TX ? txRate_ : rate_; }
    SoapySDR::RangeList getSampleRateRange(const int, const size_t) const override { return {getenv("ONAIR_TEST_FULL_DUPLEX") ? SoapySDR::Range(1e6, 20e6) : SoapySDR::Range(kRate, kRate)}; }
    std::vector<std::string> getStreamFormats(const int, const size_t) const override { return {SOAPY_SDR_CF32}; }
    std::string getNativeStreamFormat(const int, const size_t, double& fullScale) const override { fullScale = 1.0; return SOAPY_SDR_CF32; }

    SoapySDR::Stream* setupStream(const int dir, const std::string& fmt, const std::vector<size_t>& chans, const SoapySDR::Kwargs&) override {
        if (fmt != SOAPY_SDR_CF32) throw std::runtime_error("only CF32");
        if (dir == SOAPY_SDR_TX) note("TXCH", chans.empty() ? "0" : std::to_string(chans[0]));
        auto* s = new TestStream;
        s->tx = dir == SOAPY_SDR_TX;
        if (s->tx) txStreams_++;
        return reinterpret_cast<SoapySDR::Stream*>(s);
    }
    void closeStream(SoapySDR::Stream* st) override {
        auto* s = reinterpret_cast<TestStream*>(st);
        if (s->tx) txStreams_--;
        delete s;
        gLastEndMs = nowMs();
    }
    size_t getStreamMTU(SoapySDR::Stream*) const override { return 1 << 15; }

    int activateStream(SoapySDR::Stream* st, const int, const long long, const size_t) override {
        auto* s = reinterpret_cast<TestStream*>(st);
        if (s->tx) { s->active = true; note("TXACTIVE", "1"); return 0; }
        const char* next = getenv("ONAIR_TEST_DEAD_NEXT");
        const bool silent = next && *next == '1';
        if (silent) note("DEAD_NEXT", "0");
        if (const char* dead = getenv("ONAIR_TEST_DEAD_REOPEN_MS"); silent || (dead && nowMs() - gLastEndMs.load() < atol(dead))) {
            note("DEAD_STREAMS", std::to_string(atoi(getenv("ONAIR_TEST_DEAD_STREAMS") ? getenv("ONAIR_TEST_DEAD_STREAMS") : "0") + 1));
            s->active = true;   // "started", and silent
            return 0;
        }
        DeviceInfo d; d.kind = DeviceInfo::Synthetic;
        TuneSettings t;
        t.synth.snrDb = 30;
        t.synth.tx.s2field1 = 1;   // 8K
        t.synth.tx.giIdx = 3;      // 1/8
        const char* pace = getenv("ONAIR_TEST_PACE");
        t.synth.pace = pace ? atof(pace) : 1.0;
        s->src = makeSource(d);
        std::string err;
        if (!s->src->start(t, s->ring, err)) return SOAPY_SDR_STREAM_ERROR;
        s->active = true;
        return 0;
    }
    int deactivateStream(SoapySDR::Stream* st, const int, const long long) override {
        auto* s = reinterpret_cast<TestStream*>(st);
        if (s->tx) { s->active = false; note("TXACTIVE", "0"); return 0; }
        if (s->src) { s->src->stop(); s->src.reset(); }
        s->active = false;
        gLastEndMs = nowMs();
        return 0;
    }
    // the samples the host sends: appended to ONAIR_TEST_TX_FILE (complex float); ONAIR_TEST_TX_STALL=1: the radio takes nothing (a timeout every call)
    int writeStream(SoapySDR::Stream* st, const void* const* buffs, const size_t n, int& flags, const long long, const long timeoutUs) override {
        auto* s = reinterpret_cast<TestStream*>(st);
        flags = 0;
        if (!s->tx) return SOAPY_SDR_NOT_SUPPORTED;
        if (getenv("ONAIR_TEST_TX_STALL")) { std::this_thread::sleep_for(std::chrono::microseconds(std::min<long>(timeoutUs, 2000))); return SOAPY_SDR_TIMEOUT; }
        if (const char* path = getenv("ONAIR_TEST_TX_FILE")) if (FILE* f = fopen(path, "ab")) { fwrite(buffs[0], sizeof(cf32), n, f); fclose(f); }
        return (int)n;
    }
    int readStream(SoapySDR::Stream* st, void* const* buffs, const size_t n, int& flags, long long& timeNs, const long timeoutUs) override {
        auto* s = reinterpret_cast<TestStream*>(st);
        flags = 0; timeNs = 0;
        const auto t0 = std::chrono::steady_clock::now();
        while (getenv("ONAIR_TEST_RX_HANG")) std::this_thread::sleep_for(std::chrono::milliseconds(5));   // a driver that does not come back
        if (getenv("ONAIR_TEST_RX_OVERFLOW") && ++s->reads % 2) return SOAPY_SDR_OVERFLOW;
        for (;;) {
            if (s->ring.available() > 0) return (int)s->ring.read(reinterpret_cast<cf32*>(buffs[0]), n);
            if (std::chrono::steady_clock::now() - t0 > std::chrono::microseconds(timeoutUs)) return SOAPY_SDR_TIMEOUT;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

private:
    double freq_ = 0, rate_ = kRate, gain_ = 0, corr_ = 0, txRate_ = kRate;
    std::map<std::string, std::string> settings_ = TestState().settings;
    std::map<std::string, std::string> txSettings_ = TestState().txSettings;
    std::map<std::string, double> txStageGain_;
    int txSetWrites = 0;
    bool agc_ = true;
    std::string antenna_ = "RX1", txAntenna_ = TestState().txAntenna;
    int txAntWrites_ = 0, txStreams_ = 0;
    std::string clk_ = "internal", tm_ = "internal";
};

SoapySDR::KwargsList findTest(const SoapySDR::Kwargs& args) {
    SoapySDR::KwargsList out;
    if (args.count("driver") && args.at("driver") != "onairtest") return out;
    SoapySDR::Kwargs k;
    k["driver"] = "onairtest";
    k["label"] = "OnAir synthetic radio";
    k["serial"] = "0001";
    out.push_back(k);
    return out;
}
SoapySDR::Device* makeTest(const SoapySDR::Kwargs&) { return new OnAirTestDevice; }

SoapySDR::Registry gRegistration("onairtest", &findTest, &makeTest, SOAPY_SDR_ABI_VERSION);

// A radio whose gains are gain reductions, as SoapySDRPlay3 has them (IFGR 20-59 dB, RFGR the LNA state 0-9; more is less), with
// SoapySDR's own overall gain (the elements filled in order from their minimum)
class OnAirTestGrDevice : public OnAirTestDevice {
public:
    std::string getDriverKey() const override { return "onairtestgr"; }
    std::vector<std::string> listGains(const int, const size_t) const override { return {"IFGR", "RFGR"}; }
    SoapySDR::Range getGainRange(const int, const size_t, const std::string& name) const override { return name == "IFGR" ? SoapySDR::Range(20, 59) : SoapySDR::Range(0, 9); }
    void setGain(const int, const size_t, const std::string& name, const double g) override { (name == "IFGR" ? ifgr_ : rfgr_) = g; note(name, std::to_string((int)std::lround(g))); }
    double getGain(const int, const size_t, const std::string& name) const override { return name == "IFGR" ? ifgr_ : rfgr_; }
    void setGain(const int d, const size_t c, const double g) override { SoapySDR::Device::setGain(d, c, g); }
    double getGain(const int d, const size_t c) const override { return SoapySDR::Device::getGain(d, c); }
    SoapySDR::Range getGainRange(const int d, const size_t c) const override { return SoapySDR::Device::getGainRange(d, c); }
private:
    double ifgr_ = 40, rfgr_ = 0;
};
SoapySDR::KwargsList findTestGr(const SoapySDR::Kwargs& args) {
    SoapySDR::KwargsList out;
    if (args.count("driver") && args.at("driver") != "onairtestgr") return out;
    SoapySDR::Kwargs k;
    k["driver"] = "onairtestgr";
    k["label"] = "OnAir gain-reduction radio";
    k["serial"] = "0002";
    out.push_back(k);
    return out;
}
SoapySDR::Device* makeTestGr(const SoapySDR::Kwargs&) { return new OnAirTestGrDevice; }
SoapySDR::Registry gRegistrationGr("onairtestgr", &findTestGr, &makeTestGr, SOAPY_SDR_ABI_VERSION);

// A module under a name that searches the network ("iris", as SoapyIris does): its find() notes that it was called (#215: listing must not
// call it while network discovery is off). It lists one radio when it is asked.
SoapySDR::KwargsList findNet(const SoapySDR::Kwargs& args) {
    setenv("ONAIR_TEST_NETFIND", "1", 1);
    SoapySDR::KwargsList out;
    if (args.count("driver") && args.at("driver") != "iris") return out;
    SoapySDR::Kwargs k;
    k["driver"] = "iris";
    k["label"] = "OnAir network test radio";
    k["serial"] = "0003";
    out.push_back(k);
    return out;
}
SoapySDR::Registry gRegistrationNet("iris", &findNet, &makeTest, SOAPY_SDR_ABI_VERSION);
}
