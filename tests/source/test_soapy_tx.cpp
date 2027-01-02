// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The SoapySDR transmitter on the fake radio (soapy_testdriver.cpp, linked into this program): what a stop puts back, a transmit antenna the driver
// refuses, which gain stages are offered, and the receive side of the same radio (the observation of the predistortion).
#include "dect2/source/source.h"
#include <SoapySDR/Device.hpp>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <thread>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

namespace {
std::string env(const char* k) { const char* v = getenv(k); return v ? v : "-"; }

DeviceInfo radio() {
    DeviceInfo d;
    d.kind = DeviceInfo::Soapy;
    d.soapyArgs = "driver=onairtest";
    d.canTransmit = true;
    return d;
}

TxTune tune(std::map<std::string, std::string> settings = {}) {
    TxTune t;
    t.centerHz = 433e6;
    t.sampleRate = 2e6;
    for (auto& [k, v] : settings) t.radio[k] = v;
    return t;
}

// The radio between two transmissions, reached through SoapySDR itself (ONAIR_TEST_KEEP: it keeps its state)
struct Radio {
    SoapySDR::Device* dev = SoapySDR::Device::make("driver=onairtest");
    ~Radio() { SoapySDR::Device::unmake(dev); }
    std::string tx(const char* key) const { return dev->readSetting(SOAPY_SDR_TX, 0, key); }
    std::string wide(const char* key) const { return dev->readSetting(key); }
    std::string antenna() const { return dev->getAntenna(SOAPY_SDR_TX, 0); }
};

const std::map<std::string, std::string> kAll = {{"txset.tx_amp", "1"}, {"txset.tx_band", "low"}, {"txset.tx_level", "22"},
    {"txset.tx_note", "hello"}, {"txset.testmode", "1"}, {"txset.label", "mine"}, {"txset.biastee", "1"}, {"txant", "VGA_RGB"}};

// one transmission with every setting changed, and changed again while it runs
void transmit(const char* what) {
    std::string err;
    const auto s = makeTxSink(radio());
    CHECK(s && s->open(tune(kAll), err), "%s: open: %s", what, err.c_str());
    if (!s) return;
    CHECK(env("ONAIR_TEST_TXSET_tx_amp") == "true" && env("ONAIR_TEST_SET_biastee") == "true" && env("ONAIR_TEST_TXANTENNA") == "VGA_RGB", "%s: the settings reached the radio", what);
    auto again = kAll;
    again["txset.tx_level"] = "24"; again["txant"] = "VGA_R";
    CHECK(s->retune(tune(again), err), "%s: retune: %s", what, err.c_str());
    CHECK(env("ONAIR_TEST_TXSET_tx_level") == "24" && env("ONAIR_TEST_TXSET_STREAM") == "1" && env("ONAIR_TEST_TXANT_STREAM") == "1", "%s: the retune reached the running radio", what);
    s->close();
}

void stopRestores() {
    {   // the radio as the user left it: not the driver's defaults, and with its antenna power on
        Radio r;
        r.dev->writeSetting(SOAPY_SDR_TX, 0, "tx_band", "high");
        r.dev->writeSetting(SOAPY_SDR_TX, 0, "tx_level", "6");
        r.dev->writeSetting("biastee", "true");
        r.dev->setAntenna(SOAPY_SDR_TX, 0, "VGA_RG_DIFF");
    }
    transmit("stop");
    {
        const Radio r;
        CHECK(r.tx("tx_amp") == "false", "the amplifier is off again after a stop: %s", r.tx("tx_amp").c_str());
        CHECK(r.tx("tx_band") == "high", "a choice is as it was: %s", r.tx("tx_band").c_str());
        CHECK(r.tx("tx_level") == "6", "a number changed twice is as it was before the first change: %s", r.tx("tx_level").c_str());
        CHECK(r.tx("tx_note").empty(), "an empty text is empty again: %s", r.tx("tx_note").c_str());
        CHECK(r.wide("testmode") == "false", "a device-wide switch is as it was: %s", r.wide("testmode").c_str());
        CHECK(r.wide("label").empty(), "a device-wide empty text is empty again: %s", r.wide("label").c_str());
        CHECK(r.wide("biastee") == "false", "antenna power is off after a stop, also when it was on before: %s", r.wide("biastee").c_str());
        CHECK(r.antenna() == "VGA_RG_DIFF", "the antenna is as it was: %s", r.antenna().c_str());
        CHECK(env("ONAIR_TEST_TXSET_STREAM") == "0" && env("ONAIR_TEST_TXANT_STREAM") == "0", "the settings and the antenna go back once the stream has ended");
    }
    {   // a transmission that changes nothing writes nothing, neither at the start nor at the stop
        unsetenv("ONAIR_TEST_TXSET_WRITES"); unsetenv("ONAIR_TEST_TXANT_N");
        std::string err;
        const auto s = makeTxSink(radio());
        CHECK(s->open(tune(), err), "plain open: %s", err.c_str());
        s->close();
        CHECK(env("ONAIR_TEST_TXSET_WRITES") == "-" && env("ONAIR_TEST_TXANT_N") == "-", "nothing was changed, so nothing is put back");
    }
}

// a driver that cannot read a setting back: its listed values are what the radio goes back to; without those a switch goes to off
void stopRestoresSilentDriver() {
    setenv("ONAIR_TEST_SILENT", "read", 1);
    transmit("no read back");
    unsetenv("ONAIR_TEST_SILENT");
    {
        const Radio r;
        CHECK(r.tx("tx_level") == "10", "the listed value is put back: %s", r.tx("tx_level").c_str());
    }
    setenv("ONAIR_TEST_SILENT", "all", 1);
    transmit("nothing reported");
    unsetenv("ONAIR_TEST_SILENT");
    {
        const Radio r;
        CHECK(r.tx("tx_amp") == "false", "a switch the driver reports nothing about goes back to off: %s", r.tx("tx_amp").c_str());
        CHECK(r.wide("testmode") == "false", "so does a device-wide one: %s", r.wide("testmode").c_str());
        CHECK(r.tx("tx_note").empty() && r.wide("label").empty(), "the texts are empty again: %s, %s", r.tx("tx_note").c_str(), r.wide("label").c_str());
    }
}

void refusedAntenna() {
    { Radio r; r.dev->setAntenna(SOAPY_SDR_TX, 0, "VGA_R"); }
    setenv("ONAIR_TEST_TXANT_REFUSE", "VGA_RGB", 1);
    std::string err;
    const auto s = makeTxSink(radio());
    unsetenv("ONAIR_TEST_TXACTIVE");
    CHECK(!s->open(tune({{"txant", "VGA_RGB"}}), err), "a transmission does not start on a refused antenna");
    CHECK(err.find("VGA_RGB") != std::string::npos && err.find("no relay for") != std::string::npos, "the antenna and the driver's own words are reported: %s", err.c_str());
    CHECK(env("ONAIR_TEST_TXACTIVE") == "-", "no transmit stream was started");
    s->close();
    // on a retune
    err.clear();
    CHECK(s->open(tune({{"txant", "VGA_RG_DIFF"}}), err), "open on another antenna: %s", err.c_str());
    CHECK(!s->retune(tune({{"txant", "VGA_RGB"}}), err) && err.find("VGA_RGB") != std::string::npos, "a retune to a refused antenna is reported: %s", err.c_str());
    s->close();
    CHECK(Radio().antenna() == "VGA_R", "the antenna is as it was after a refused one");
    unsetenv("ONAIR_TEST_TXANT_REFUSE");
}

void gainStages() {
    const auto offered = [] {   // the gain stages the radio offers once it has been opened
        std::string err, keys;
        const auto s = makeTxSink(radio());
        CHECK(s->open(tune(), err), "open: %s", err.c_str());
        s->close();
        DeviceInfo d = radio();
        CHECK(soapyLearnRanges(d) && !d.txSettings.empty(), "the settings of the radio are known after it was opened");
        for (const RadioSetting& x : d.txSettings) if (x.key.starts_with("txgain.")) keys += x.key + " ";
        return keys;
    };
    const std::string one = offered();
    CHECK(one.empty(), "the only gain stage is the output level itself and is not offered: %s", one.c_str());
    setenv("ONAIR_TEST_TX_STAGES", "2", 1);
    const std::string two = offered();
    CHECK(two == "txgain.TOTAL txgain.PAD ", "each of two gain stages is offered: %s", two.c_str());
    unsetenv("ONAIR_TEST_TX_STAGES");
}

// The receive side of the transmitting radio, for the predistortion
void observation() {
    std::string err;
    double rate = 0;
    IqRing ring(1u << 20);
    {
        const auto s = makeTxSink(radio());
        CHECK(s->open(tune(), err) && !s->fullDuplex(), "a driver that says it is half duplex is taken at its word");
        s->close();
        CHECK(!s->fullDuplex(), "a closed radio offers no observation");
    }
    setenv("ONAIR_TEST_FULL_DUPLEX", "1", 1);
    {
        const auto s = makeTxSink(radio());
        CHECK(s->open(tune(), err) && s->fullDuplex(), "a full-duplex driver offers the observation: %s", err.c_str());
        CHECK(s->openObservation(tune(), 4e6, 10, 0, ring, rate, err) && rate == 4e6, "two clocks: another observation rate is fine: %s", err.c_str());
        for (int i = 0; i < 200 && ring.available() < 10000; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        CHECK(ring.available() >= 10000 && s->observationOverflows() == 0, "the observation delivers samples");
        setenv("ONAIR_TEST_RX_OVERFLOW", "1", 1);
        for (int i = 0; i < 200 && s->observationOverflows() == 0; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        CHECK(s->observationOverflows() > 0, "the overflows of the driver are counted");
        s->close();
        const auto rx = makeSource(radio());   // a second radio as the observation receiver
        TuneSettings t;
        t.sampleRate = 4e6;
        CHECK(rx->start(t, ring, err), "receive: %s", err.c_str());
        for (int i = 0; i < 200 && rx->driverOverflows() == 0; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        CHECK(rx->driverOverflows() > 0, "a receiver reports the overflows of its driver");
        rx->stop();
        unsetenv("ONAIR_TEST_RX_OVERFLOW");
    }
    setenv("ONAIR_TEST_SHARED_CLOCK", "1", 1);
    {
        const auto s = makeTxSink(radio());
        CHECK(s->open(tune(), err), "open: %s", err.c_str());
        err.clear();
        CHECK(!s->openObservation(tune(), 4e6, 10, 0, ring, rate, err), "one clock: an observation rate that moves the transmitter is given up");
        CHECK(err.find("one sample clock") != std::string::npos && err.find("2.000 to 4.000") != std::string::npos, "and the reason is told: %s", err.c_str());
        CHECK(env("ONAIR_TEST_TXRATE") == "2000000" , "the transmitter is back at its own rate: %s", env("ONAIR_TEST_TXRATE").c_str());
        err.clear();
        CHECK(s->openObservation(tune(), 0, 10, 0, ring, rate, err) && rate == 2e6, "one clock: the transmit rate itself works: %s", err.c_str());
        // the driver hangs in a read: the transmission still ends, first, and close() returns
        setenv("ONAIR_TEST_RX_HANG", "1", 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        const auto t0 = std::chrono::steady_clock::now();
        s->close();
        const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        CHECK(dt < 2.0, "close took %.1f s with a hanging receiver", dt);
        unsetenv("ONAIR_TEST_RX_HANG");
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    unsetenv("ONAIR_TEST_SHARED_CLOCK");
    unsetenv("ONAIR_TEST_FULL_DUPLEX");
}
}

int main() {
    setenv("SOAPY_SDR_ROOT", "/nonexistent", 1);   // the driver modules of this computer are not loaded: only the fake radio
    setenv("SOAPY_SDR_PLUGIN_PATH", "", 1);
    setenv("ONAIR_TEST_KEEP", "1", 1);
    stopRestores();
    stopRestoresSilentDriver();
    refusedAntenna();
    gainStages();
    observation();
    printf(fails ? "soapy transmit tests FAILED\n" : "soapy transmit tests passed\n");
    return fails ? 1 : 0;
}
