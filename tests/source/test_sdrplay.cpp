// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RSPduo regression through the public IqSource interface and a strict vendor-library fake.
// Runs on Windows, Linux and macOS; never opens a real radio.
#include "../../core/src/source/native_common.h"
#include "dect2/engine/device_claims.h"
#include <filesystem>
#include <functional>
#include <iostream>
#include <random>
#include <sstream>
using namespace dect2;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::cerr << "FAIL line " << __LINE__ << ": " #c << '\n'; ++failures; } } while (0)

static bool samples(IqRing& ring) {
    std::vector<cf32> b(65536);
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < end) {
        const auto n = ring.read(b.data(), b.size());
        if (n) {
            for (size_t i = 0; i < n; ++i)
                if (std::abs(b[i] - cf32(0.5f, -0.25f)) > 1e-6f) return false;
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
}

// the frequency and the rms amplitude of what the source delivers (a tone), at the rate it runs at; what an earlier setting left is skipped
static double toneHz(IqRing& ring, double rate, double& amp) {
    std::vector<cf32> buf(1 << 14), got;
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    while (ring.read(buf.data(), buf.size())) {}
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
    while (std::chrono::steady_clock::now() < end && got.size() < 8192) {
        const size_t n = ring.read(buf.data(), std::min(buf.size(), (size_t)8192 - got.size()));
        got.insert(got.end(), buf.begin(), buf.begin() + (long)n);
        if (!n) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    amp = 0;
    if (got.size() < 1024) return -1e300;
    std::complex<double> a = 0;
    double p = 0;
    for (size_t i = 0; i + 1 < got.size(); i++) { a += std::complex<double>(got[i + 1]) * std::conj(std::complex<double>(got[i])); p += std::norm(std::complex<double>(got[i])); }
    amp = std::sqrt(p / (double)(got.size() - 1));
    return std::arg(a) * rate / (2 * 3.14159265358979323846);
}

// Every call the driver makes with one tuner of an RSPduo in use, as the fake writes them down: the reference was taken from the driver before it
// could run both tuners (#1080), and with one tuner in use nothing may change.
static const char* const kSingleTunerCalls =
#include "sdrplay_single_calls.inc"
;
static std::string singleTunerCalls(const std::vector<DeviceInfo>& devices, IqRing& ring, const char* (*log)(int)) {
    std::string err;
    log(1);
    for (int port : {0, 1, 2}) {
        auto src = native::makeSdrplay(devices[(size_t)port]);
        TuneSettings t;
        t.centerHz = 7.1e6; t.sampleRate = 2e6; t.bandwidthMhz = 0.2; t.gainDb = 20; t.biasTee = true;
        CHECK(src->start(t, ring, err));
        t.centerHz = 14.2e6; CHECK(src->retune(t, err));
        t.gainDb = 35; t.radio["ppm"] = "1.5"; t.radio["rfnotch"] = "1"; t.radio["dabnotch"] = "1"; CHECK(src->retune(t, err));
        t.radio["agc"] = "slow"; CHECK(src->retune(t, err));
        t.biasTee = false; CHECK(src->retune(t, err));
        for (double rate : {250e3, 8e6}) { t.sampleRate = rate; CHECK(src->retune(t, err)); }
        src->stop();
        for (const char* lowIf : {"450", "1620", "2048"}) { t.sampleRate = 1e6; t.radio["lowif"] = lowIf; CHECK(src->start(t, ring, err)); src->stop(); }
        t.radio.erase("lowif"); t.scanMode = true; t.sampleRate = 8e6;
        CHECK(src->start(t, ring, err));
        t.centerHz = 21e6; CHECK(src->retune(t, err));
        src->stop();
    }
    return log(1);
}

// ---- both tuners of one RSPduo, each with a receiver of its own (#1080)

static double (*fakeState)(const char*);
static void (*fakeSet)(const char*, double);
static int violations() { return (int)std::max(0.0, fakeState("sdrplay.violations")); }
static bool within(double seconds, const std::function<bool()>& f) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!f()) {
        if (std::chrono::steady_clock::now() > end) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
}
// Whether the ring now fills with the samples of that tuner (0 or 1) on that frequency: the fake's dual stream says both in its samples
static bool hears(IqRing& ring, int tuner, double hz, double seconds = 2) {
    ring.clear();
    std::vector<cf32> b(1 << 16);
    const float q = (float)std::lround(hz / 4e9 * 32768) / 32768;
    return within(seconds, [&] {
        const size_t n = ring.read(b.data(), b.size());
        return n && std::abs(b[n - 1] - cf32(tuner ? -0.5f : 0.5f, q)) < 0.003f;
    });
}
// The same for a radio used alone, whose samples are always the same
static bool hearsAlone(IqRing& ring, double seconds = 4) {
    ring.clear();
    cf32 b[256];
    return within(seconds, [&] { const size_t n = ring.read(b, 256); return n && std::abs(b[n - 1] - cf32(0.5f, -0.25f)) < 0.003f; });
}
static double measuredRate(IqRing& ring) {
    std::vector<cf32> b(1 << 16);
    ring.clear();
    size_t n = 0;
    const auto t0 = std::chrono::steady_clock::now();
    double sec = 0;
    while (sec < 2) { n += ring.read(b.data(), b.size()); std::this_thread::sleep_for(std::chrono::milliseconds(1)); sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }
    return (double)n / sec;
}

static void bothTuners(const std::vector<DeviceInfo>& devices) {
    IqRing ra(1 << 21), rb(1 << 21);
    std::string ea, eb;
    TuneSettings ta, tb;
    ta.centerHz = 100e6; ta.sampleRate = 2e6; ta.bandwidthMhz = 0.2; ta.radio["ppm"] = "1.5";
    tb.centerHz = 1090e6; tb.sampleRate = 1e6; tb.bandwidthMhz = 0.2; tb.biasTee = true; tb.radio["rfnotch"] = "1";
    auto inits = [] { return fakeState("sdrplay.inits"); };
    auto dual = [] { return fakeState("sdrplay.mode") == 2; };
    fakeSet("sdrplay.violations", 0);

    for (int first : {0, 1}) {   // whichever tuner was first
        auto a = native::makeSdrplay(devices[0]), b = native::makeSdrplay(devices[1]);
        IqRing &r1 = first ? rb : ra, &r2 = first ? ra : rb;
        auto &s1 = first ? b : a, &s2 = first ? a : b;
        CHECK(s1->start(first ? tb : ta, r1, ea) && hearsAlone(r1) && !dual());
        const auto lost = r1.lostAtSource();
        CHECK(s2->start(first ? ta : tb, r2, eb) && eb.empty() && dual());
        CHECK(hears(ra, 0, 100e6) && hears(rb, 1, 1090e6));
        CHECK(r1.lostAtSource() > lost);   // the change over is a gap the receiver knows of
        CHECK(a->sampleRate() == 2e6 && b->sampleRate() == 1e6);
        CHECK(fakeState("sdrplay.fs") == 6e6 && fakeState("sdrplay.if") == 1620 && fakeState("sdrplayB.if") == 1620);
        CHECK(fakeState("sdrplayB.bias") == 1 && fakeState("sdrplay.biasDuo") == 0 && fakeState("sdrplayB.rfNotch") == 1 && fakeState("sdrplay.rfNotchDuo") == 0);
        CHECK(fakeState("sdrplay.ppm") == (first ? 0 : 1.5));   // the first receiver's correction, until one of them changes it
        std::vector<DeviceInfo> now;
        native::listSdrplay(now);
        CHECK(now.size() == 3);

        const double n = inits();
        const auto lostA = ra.lostAtSource(), lostB = rb.lostAtSource();
        TuneSettings t = tb;
        t.centerHz = 433e6; t.radio["ppm"] = "2.5"; CHECK(b->retune(t, eb) && hears(rb, 1, 433e6) && hears(ra, 0, 100e6) && fakeState("sdrplay.ppm") == 2.5);
        t.sampleRate = 250e3; CHECK(b->retune(t, eb) && b->sampleRate() == 250e3 && hears(rb, 1, 433e6) && fakeState("sdrplayB.decim") == 8);
        t.sampleRate = 8e6; eb.clear(); CHECK(b->retune(t, eb) && b->sampleRate() == 2e6 && eb.find("only offers 2.00 Msps") != std::string::npos && hears(rb, 1, 433e6));
        b->stop();
        CHECK(fakeState("sdrplayB.bias") == 0 && hears(ra, 0, 100e6));
        native::listSdrplay(now = {});
        CHECK(now.size() == 3);
        CHECK(b->start(tb, rb, eb) && hears(rb, 1, 1090e6) && hears(ra, 0, 100e6));
        a->stop();
        CHECK(hears(rb, 1, 1090e6));
        CHECK(a->start(ta, ra, ea) && hears(ra, 0, 100e6) && hears(rb, 1, 1090e6));
        CHECK(inits() == n && ra.lostAtSource() == lostA && rb.lostAtSource() == lostB);   // none of it interrupted the other tuner
        b->stop();
        CHECK(dual());
        t = ta; t.sampleRate = 8e6; ea.clear();   // alone again: its own next restart gives it the whole radio
        CHECK(a->retune(t, ea) && ea.empty() && !dual() && a->sampleRate() == 8e6 && hearsAlone(ra));
        a->stop();
        CHECK(fakeState("sdrplay.selected") == 0 && fakeState("sdrplay.init") == 0);
    }
    {   // a rate that is not 2 Msps by a power of two stays exactly what the first receiver runs at
        auto a = native::makeSdrplay(devices[2]), b = native::makeSdrplay(devices[1]);
        TuneSettings t = ta;
        t.centerHz = 7.1e6; t.sampleRate = 1.2e6; t.rateChosen = true;
        CHECK(a->start(t, ra, ea) && b->start(tb, rb, eb) && a->sampleRate() == 1.2e6);
        CHECK(hears(ra, 0, 7.1e6) && fakeState("sdrplay.amPortDuo") == 1);
        const double rate = measuredRate(ra);
        CHECK(rate > 1.05e6 && rate < 1.35e6);
        a->stop();
        auto a50 = native::makeSdrplay(devices[0]);   // the other input of the same tuner
        CHECK(a50->start(ta, ra, ea) && hears(ra, 0, 100e6) && fakeState("sdrplay.amPortDuo") == 0);
    }
    {   // refusals and failed changes leave the first receiver running
        auto a = native::makeSdrplay(devices[0]), b = native::makeSdrplay(devices[1]);
        TuneSettings fast = ta;
        fast.sampleRate = 8e6;
        CHECK(a->start(fast, ra, ea));
        double n = inits();
        eb.clear();
        CHECK(!b->start(tb, rb, eb) && eb.find("8.00 Msps") != std::string::npos && eb.find("2 Msps or less") != std::string::npos);
        CHECK(inits() == n && a->sampleRate() == 8e6 && hearsAlone(ra));
        CHECK(a->retune(ta, ea));
        for (const char* fail : {"sdrplay.dualFail", "sdrplay.dualInitFail"}) {
            fakeSet(fail, 1);
            n = inits();
            CHECK(!b->start(tb, rb, eb) && !eb.empty());
            CHECK(within(4, [&] { return inits() == n + 1; }) && !dual() && a->sampleRate() == 2e6 && hearsAlone(ra));
            fakeSet(fail, 0);
        }
        // the second one is held to 2 Msps too, and still is when both come back after an unplug
        CHECK(b->start(fast, rb, eb) && b->sampleRate() == 2e6 && hears(rb, 1, 100e6));
        n = inits();
        fakeSet("sdrplay.remove", 1);
        CHECK(within(5, [&] { return inits() >= n + 1 && dual() && fakeState("sdrplay.init") == 1; }));
        CHECK(hears(ra, 0, 100e6, 5) && hears(rb, 1, 100e6, 5) && a->sampleRate() == 2e6 && b->sampleRate() == 2e6);
        // back after an unplug, but not with both tuners: one of them runs, and the other one's tries do not interrupt it every second
        fakeSet("sdrplay.dualFail", 1);
        n = inits();
        fakeSet("sdrplay.remove", 1);
        std::this_thread::sleep_for(std::chrono::seconds(6));
        CHECK(inits() >= n + 1 && inits() <= n + 2 && !dual() && fakeState("sdrplay.init") == 1);
        fakeSet("sdrplay.dualFail", 0);
    }
    CHECK(fakeState("sdrplay.selected") == 0 && violations() == 0);
    CHECK(deviceClaimKey(devices[0]) == deviceClaimKey(devices[2]) && deviceClaimKey(devices[0]) != deviceClaimKey(devices[1]));
    DeviceInfo a2 = devices[0], b2 = devices[1];
    a2.name = "SDRplay RSP2 1 antenna A"; b2.name = "SDRplay RSP2 1 antenna B";
    CHECK(deviceClaimKey(a2) == deviceClaimKey(b2));
}

// The settings and overload reports of a receiver that joins, stops and comes back while the other tuner's one runs
static void bothTunersJoining(const std::vector<DeviceInfo>& devices, const char* (*log)(int)) {
    IqRing ra(1 << 21), rb(1 << 21);
    std::string ea, eb;
    TuneSettings ta, tb;
    ta.centerHz = 100e6; ta.sampleRate = 2e6; ta.bandwidthMhz = 0.2;
    tb = ta; tb.centerHz = 1090e6; tb.radio["agc"] = "slow";
    auto a = native::makeSdrplay(devices[0]), b = native::makeSdrplay(devices[1]);
    auto counts = [](IqSource& s) { const auto n = s.adcOverloadSamples(); return within(3, [&] { return s.adcOverloadSamples() > n; }); };
    auto countStands = [](IqSource& s, IqRing& ring) {   // while a quarter of a second of samples comes in
        const auto n = s.adcOverloadSamples();
        std::vector<cf32> b(1 << 16);
        size_t got = 0;
        ring.clear();
        return within(5, [&] { got += ring.read(b.data(), b.size()); return (double)got >= s.sampleRate() / 4; }) && s.adcOverloadSamples() == n;
    };

    // the first receiver is overloaded when the radio changes over: the API reports nothing about it afterwards, so it is not any more. The report
    // for the second one's tuner comes before Init returns.
    CHECK(a->start(ta, ra, ea) && counts(*a));
    fakeSet("sdrplay.initLingerMs", 150);
    CHECK(b->start(tb, rb, eb));
    fakeSet("sdrplay.initLingerMs", 0);
    CHECK(countStands(*a, ra));
    CHECK(counts(*b));

    // the radio's own AGC goes off with the update that brings the second tuner back
    CHECK(fakeState("sdrplayB.agc") == 3);
    b->stop();
    tb.radio["agc"] = "off";
    log(1);
    CHECK(b->start(tb, rb, eb));
    bool sent = false;
    std::istringstream lines(log(1));
    for (std::string l; std::getline(lines, l);) {
        unsigned tuner = 0, why = 0;
        if (sscanf(l.c_str(), "Update tuner%u %x", &tuner, &why) == 2 && tuner == 2 && (why & 0x01000000)) sent = true;   // Update_Ctrl_Agc
    }
    CHECK(sent && fakeState("sdrplayB.agc") == 0);

    // a start that the radio refused, tried again: the tuner gets the new settings, not those from before
    b->stop();
    tb.centerHz = 433e6;
    fakeSet("sdrplay.updateFail", 1);
    CHECK(!b->start(tb, rb, eb));
    fakeSet("sdrplay.updateFail", 0);
    CHECK(b->start(tb, rb, eb) && hears(rb, 1, 433e6) && hears(ra, 0, 100e6));
    // the same retune twice, the first one refused
    tb.centerHz = 868e6;
    fakeSet("sdrplay.updateFail", 1);
    CHECK(!b->retune(tb, eb));
    fakeSet("sdrplay.updateFail", 0);
    CHECK(b->retune(tb, eb) && hears(rb, 1, 868e6));

    // an overload that is over while a rate change has the receiver stopped (its antenna power goes off there): the count stands still
    tb.biasTee = true;
    CHECK(b->retune(tb, eb));
    fakeSet("sdrplay.overloadTuner", 2);
    CHECK(counts(*b));
    fakeSet("sdrplay.correctInUpdate", 2);
    tb.sampleRate = 1e6;
    CHECK(b->retune(tb, eb) && fakeState("sdrplay.correctInUpdate") == 0);
    CHECK(countStands(*b, rb));
    fakeSet("sdrplay.overloadTuner", 2);
    CHECK(counts(*b));
    tb.biasTee = false; tb.sampleRate = 2e6; tb.centerHz = 1090e6;
    b->stop(); a->stop();

    // a change the radio refused is not what the first receiver runs with after the change over
    CHECK(a->start(ta, ra, ea));
    TuneSettings t = ta;
    t.centerHz = 200e6;
    fakeSet("sdrplay.updateFail", 1);
    CHECK(!a->retune(t, ea));
    fakeSet("sdrplay.updateFail", 0);
    CHECK(b->start(tb, rb, eb) && hears(ra, 0, 100e6) && hears(rb, 1, 1090e6));
    b->stop(); a->stop();

    // a radio that does not offer both tuners: the first receiver is interrupted once, not with every try
    CHECK(a->start(ta, ra, ea));
    fakeSet("sdrplay.noDual", 1);
    const double n = fakeState("sdrplay.inits");
    CHECK(!b->start(tb, rb, eb) && eb.find("both of its tuners at once") != std::string::npos && eb.find("only its second tuner") == std::string::npos);
    CHECK(within(4, [&] { return fakeState("sdrplay.init") == 1 && fakeState("sdrplay.inits") > n; }) && hearsAlone(ra) && fakeState("sdrplay.inits") == n + 1);
    fakeSet("sdrplay.noDual", 0);
    a->stop();
    for (const auto& r : devices[0].settings)
        if (r.key == "lowif") CHECK(r.help.find("on one tuner") == std::string::npos && r.help.find("both tuners") != std::string::npos);
    CHECK(fakeState("sdrplay.selected") == 0 && violations() == 0);
}

// Calls of the API that never return (a stuck service, #319, #1101): both receivers still stop within the driver's time limits, and are gone when
// the calls come back. Then the radio works again.
static void stuckCalls(const std::vector<DeviceInfo>& devices) {
    enum { Update = 1, GetDevices, Select };
    IqRing ra(1 << 21), rb(1 << 21);
    std::string ea, eb;
    TuneSettings ta, tb;
    ta.centerHz = 100e6; ta.sampleRate = 2e6; ta.bandwidthMhz = 0.2;
    tb = ta; tb.centerHz = 1090e6;
    std::unique_ptr<IqSource> a, b;
    auto hang = [](int call, unsigned why, int tuner) { fakeSet("sdrplay.hung", 0); fakeSet("sdrplay.hangWhy", why); fakeSet("sdrplay.hangTuner", tuner); fakeSet("sdrplay.hang", call); };
    auto isHung = [] { return within(3, [] { return fakeState("sdrplay.hung") >= 1; }); };
    auto stopSeconds = [](IqSource& s) {
        const auto t0 = std::chrono::steady_clock::now();
        s.stop();
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
    auto start = [&](bool both) {
        a = native::makeSdrplay(devices[0]); b = native::makeSdrplay(devices[1]);
        CHECK(a->start(ta, ra, ea) && hearsAlone(ra));
        if (both) CHECK(b->start(tb, rb, eb) && hears(ra, 0, 100e6) && hears(rb, 1, 1090e6));
    };
    auto back = [&] {   // the sources are gone when the stuck calls return
        a.reset(); b.reset();
        fakeSet("sdrplay.hang", 0);
        CHECK(within(20, [] { return fakeState("sdrplay.selected") == 0 && fakeState("sdrplay.init") == 0; }));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    };
    // the acknowledgement of an overload, called from the API's own thread
    start(true);
    hang(Update, 0x04000000, 0);   // Update_Ctrl_OverloadMsgAck
    fakeSet("sdrplay.overloadTuner", 1);
    CHECK(isHung());
    CHECK(stopSeconds(*b) < 15 && stopSeconds(*a) < 15);
    back();
    // a retune of tuner 1 while tuner 2 is stopped, then tuner 1 itself
    start(true);
    hang(Update, 0x00020000, 1);   // Update_Tuner_Frf
    std::thread retune([&] { TuneSettings t = ta; t.centerHz = 200e6; std::string e; CHECK(!a->retune(t, e) && !e.empty()); });
    CHECK(isHung());
    CHECK(stopSeconds(*b) < 15 && stopSeconds(*a) < 15);
    retune.join();
    back();
    // the list of radios and the selection, when the second receiver starts: the first one stops all the same
    for (int call : {GetDevices, Select}) {
        start(false);
        hang(call, 0, 0);
        std::thread join([&] { std::string e; CHECK(!b->start(tb, rb, e) && e.find("does not answer") != std::string::npos); });
        CHECK(isHung());
        CHECK(stopSeconds(*a) < 15);
        join.join();
        const auto t0 = std::chrono::steady_clock::now();   // a rescan does not wait for the stuck call
        std::vector<DeviceInfo> now;
        native::listSdrplay(now);
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(5) && fakeState("sdrplay.hang") == call);
        back();
    }
    // Init for both tuners, which comes back with success after everybody left
    start(false);
    fakeSet("sdrplay.initDelayMs", 16000);
    std::thread join([&] { std::string e; CHECK(!b->start(tb, rb, e) && e.find("does not answer") != std::string::npos); });
    CHECK(within(3, [] { return fakeState("sdrplay.mode") == 2; }));
    CHECK(stopSeconds(*a) < 14);
    join.join();
    fakeSet("sdrplay.initDelayMs", 0);
    back();
    // Uninit, which returns only after it was given up in a rate change: the radio is opened again at the new rate. Used alone, and in dual tuner
    // mode after the other receiver stopped.
    for (bool both : {false, true}) {
        start(both);
        b->stop();
        TuneSettings t = ta;
        t.sampleRate = 4e6;
        fakeSet("sdrplay.uninitDelayMs", 5000);
        CHECK(a->retune(t, ea));
        fakeSet("sdrplay.uninitDelayMs", 0);
        CHECK(within(20, [&] { return hearsAlone(ra, 0.2) && fakeState("sdrplay.init") == 1 && fakeState("sdrplay.fs") == 4e6; }));
        CHECK(a->sampleRate() == 4e6 && fakeState("sdrplay.mode") == 1 && violations() == 0);
        a->stop();
    }
    start(true);
    a->stop(); b->stop();
    CHECK(fakeState("sdrplay.selected") == 0 && violations() == 0);
}

// Two threads start, retune and stop the two receivers at random, for the thread sanitizer; at the end both still work.
static void bothTunersAtRandom(const std::vector<DeviceInfo>& devices, int rounds) {
    IqRing rings[2] = {IqRing(1 << 18), IqRing(1 << 18)};
    std::unique_ptr<IqSource> src[2] = {native::makeSdrplay(devices[0]), native::makeSdrplay(devices[1])};
    TuneSettings last[2];
    int started[2] = {0, 0};
    auto play = [&](int i) {
        std::mt19937 rnd((unsigned)(i + 1));
        TuneSettings& t = last[i];
        t.bandwidthMhz = 0.2;
        for (int k = 0; k < rounds; k++) {
            std::string e;
            t.sampleRate = std::vector<double>{2e6, 1e6, 1.2e6, 250e3, 1.2e6, 2e6, 500e3, 4e6}[rnd() % 8];
            t.centerHz = 1e6 * (10 + rnd() % 1500);
            t.biasTee = rnd() % 2;
            if (src[i]->start(t, rings[i], e)) {
                started[i]++;
                for (unsigned j = rnd() % 4; j > 0; j--) {
                    t.centerHz = 1e6 * (10 + rnd() % 1500); t.gainDb = rnd() % 60; t.radio["ppm"] = std::to_string(rnd() % 3);
                    if (rnd() % 3 == 0) t.sampleRate = rnd() % 2 ? 500e3 : 2e6;
                    src[i]->retune(t, e);
                    std::this_thread::sleep_for(std::chrono::milliseconds(rnd() % 20));
                }
            }
            src[i]->stop();
            if (rnd() % 2) std::this_thread::sleep_for(std::chrono::milliseconds(rnd() % 150));   // now and then both are stopped, and the next pair changes the radio over again
        }
    };
    std::thread other(play, 1);
    play(0);
    other.join();
    CHECK(started[0] > rounds / 2 && started[1] > rounds / 2);
    CHECK(fakeState("sdrplay.selected") == 0 && fakeState("sdrplay.init") == 0);
    std::string e;
    for (int i : {0, 1}) { last[i].sampleRate = 1e6; CHECK(src[i]->start(last[i], rings[i], e)); }
    for (int i : {0, 1}) CHECK(hears(rings[i], i, last[i].centerHz));
    for (int i : {1, 0}) src[i]->stop();
    CHECK(violations() == 0);
}

int main(int argc, char** argv) {
    if (argc < 2) return 2;   // test_sdrplay <fake library> [rounds of the random part]
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path() / ("onair-sdrplay-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(dir);
#ifdef _WIN32
    const auto file = dir / "sdrplay_api.dll";
    _putenv_s("DECT2_NATIVE_LIBDIR", dir.string().c_str());
#else
    const auto file = dir / "libsdrplay_api.so";
    setenv("DECT2_NATIVE_LIBDIR", dir.string().c_str(), 1);
#endif
    fs::copy_file(argv[1], file);
    native::DynLib fake;
    double (*state)(const char*) = nullptr;
    void (*set)(const char*, double) = nullptr;
    const char* (*log)(int) = nullptr;
    if (!fake.open({file.string()}) || !fake.get(state, "fake_state") || !fake.get(set, "fake_set") || !fake.get(log, "fake_log")) return 2;
    set("sdrplay.model", 3);
    std::vector<DeviceInfo> devices;
    native::listSdrplay(devices);
    CHECK(devices.size() == 3);
    if (devices.size() != 3) return 1;
    CHECK(!devices[0].hasBiasTee && devices[1].hasBiasTee && !devices[2].hasBiasTee);
    CHECK(devices[2].maxFreqHz == 30e6 && devices[2].gainMaxDb == 76);
    CHECK(devices[0].minRateHz == 62500 && devices[0].maxRateHz == 10000000);
    IqRing ring(1 << 20);
    const std::string calls = singleTunerCalls(devices, ring, log);
    CHECK(calls == kSingleTunerCalls);
    if (calls != kSingleTunerCalls) std::cerr << "the calls were:\n" << calls;
    fakeState = state; fakeSet = set;
    bothTuners(devices);
    bothTunersJoining(devices, log);
    stuckCalls(devices);
    bothTunersAtRandom(devices, argc > 2 ? atoi(argv[2]) : 25);
    TuneSettings t;
    t.centerHz = 7.1e6; t.sampleRate = 2e6; t.bandwidthMhz = 0.2;
    std::string err;
    for (int port : {0, 1, 2}) {
        auto source = native::makeSdrplay(devices[port]);
        t.gainDb = 0; t.biasTee = true; // stale power-on setting must be harmless on tuner 1 / Hi-Z
        ring.clear(); err.clear();
        const bool ok = source->start(t, ring, err);
        CHECK(ok);
        if (!ok) { std::cerr << err << '\n'; continue; }
        CHECK(state("sdrplay.tuner") == (port == 1 ? 2 : 1));
        CHECK(state("sdrplay.mode") == 1);
        CHECK(state("sdrplay.biasDuo") == (port == 1 ? 1 : 0));
        CHECK(state("sdrplay.amPortDuo") == (port == 2 ? 1 : 0));
        CHECK(samples(ring)); // B has only rxChannelB and emits only StreamBCbFn
        {   // the API's overload report reaches the gain meter: samples delivered while it is on count, none after it is corrected
            // (a 14-bit stream after the radio's filter shows no clipping of its own, so Auto Gain cannot see an overdriven converter otherwise)
            const uint64_t during = source->adcOverloadSamples();
            CHECK(during > 0);
            set("sdrplay.overloadEnd", 1);
            const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (state("sdrplay.overloadEnd") == 1 && std::chrono::steady_clock::now() < until) std::this_thread::sleep_for(std::chrono::milliseconds(2));
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            const uint64_t after = source->adcOverloadSamples();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            CHECK(source->adcOverloadSamples() == after);   // clean again: the count stands still
            ring.clear();
        }
        const auto inits = state("sdrplay.inits");
        for (double gain : {0.0, 20.0, 40.0, 60.0, 76.0, 103.0}) {
            t.gainDb = gain;
            CHECK(source->retune(t, err));
            CHECK(state("sdrplay.lna") >= 0 && state("sdrplay.lna") < (port == 2 ? 5 : 7));
            CHECK(state("sdrplay.grdb") >= 20 && state("sdrplay.grdb") <= 59);
        }
        t.centerHz = 14.2e6; t.radio = {{"ppm", "1.25"}, {"rfnotch", "1"}, {"dabnotch", "1"}};
        CHECK(source->retune(t, err));
        CHECK(state("sdrplay.rf") == t.centerHz && state("sdrplay.ppm") == 1.25);
        CHECK(state(port == 2 ? "sdrplay.amNotchDuo" : "sdrplay.rfNotchDuo") == 1);
        CHECK(state("sdrplay.dabNotchDuo") == 1 && state("sdrplay.inits") == inits);
        for (double rate : {62500.0, 250000.0, 1000000.0, 2000000.0, 8000000.0, 10660000.0}) {
            t.sampleRate = rate;
            CHECK(source->retune(t, err));
            CHECK(source->sampleRate() == std::min(rate, 10e6));
            if (rate > 10e6) CHECK(err.find("only offers") != std::string::npos);
            ring.clear();
            CHECK(samples(ring));
        }
        source->stop(); source->stop();
        CHECK(state("sdrplay.selected") == 0 && state("sdrplay.init") == 0);
        CHECK(state("sdrplay.biasDuo") == 0);
        t.radio.clear(); t.biasTee = false; t.sampleRate = 2e6; t.centerHz = 7.1e6;
    }
    // Retuning while unplugged must preserve automatic reconnection, without waiting for an Init that was not started.
    auto source = native::makeSdrplay(devices[0]);
    CHECK(source->start(t, ring, err));
    set("sdrplay.absent", 1); set("sdrplay.remove", 1);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (state("sdrplay.selected") == 1 && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(state("sdrplay.selected") == 0);
    t.sampleRate = 250e3; t.centerHz = 14.2e6;
    const auto before = std::chrono::steady_clock::now();
    CHECK(source->retune(t, err));
    CHECK(std::chrono::steady_clock::now() - before < std::chrono::milliseconds(200));
    ring.clear(); set("sdrplay.absent", 0);
    CHECK(samples(ring));
    CHECK(source->sampleRate() == 250e3 && state("sdrplay.rf") == 14.2e6);
    // The same while the radio is just being opened again with the settings from before
    set("sdrplay.selectDelayMs", 400); set("sdrplay.remove", 1);
    CHECK(within(2, [&] { return state("sdrplay.selected") == 0; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    t.sampleRate = 500e3; t.centerHz = 21e6;
    CHECK(source->retune(t, err));
    ring.clear();
    CHECK(samples(ring) && source->sampleRate() == 500e3 && state("sdrplay.rf") == 21e6 && state("sdrplay.decim") == 4);
    set("sdrplay.selectDelayMs", 0);
    source->stop();
    // The radio's own AGC and the low-IF modes
    {
        t.sampleRate = 2e6; t.radio = {{"agc", "medium"}, {"agc_setpoint", "-50"}};
        CHECK(source->start(t, ring, err));
        CHECK(state("sdrplay.agc") == 2 && state("sdrplay.agcSet") == -50);
        t.radio = {{"agc", "fast"}, {"agc_setpoint", "-30"}};
        CHECK(source->retune(t, err));
        CHECK(state("sdrplay.agc") == 1 && state("sdrplay.agcSet") == -30);
        t.radio = {{"agc", "off"}};
        CHECK(source->retune(t, err));
        CHECK(state("sdrplay.agc") == 0);
        source->stop();
        t.radio = {{"lowif", "450"}}; t.sampleRate = 2e6;
        CHECK(source->start(t, ring, err));
        CHECK(state("sdrplay.if") == 450 && state("sdrplay.fs") == 2e6 && state("sdrplay.agc") == 0 && state("sdrplay.bw") == 600 && source->sampleRate() == 1e6);
        source->stop();
        t.radio = {{"lowif", "1620"}}; t.sampleRate = 6e6;
        CHECK(source->start(t, ring, err));
        CHECK(state("sdrplay.if") == 1620 && state("sdrplay.fs") == 6e6 && state("sdrplay.bw") == 1536 && source->sampleRate() == 2e6);
        source->stop();
        t.radio = {{"lowif", "2048"}}; t.sampleRate = 2e6; t.bandwidthMhz = 0.2;
        CHECK(source->start(t, ring, err));
        CHECK(state("sdrplay.if") == 2048 && state("sdrplay.fs") == 8e6 && state("sdrplay.decim") == 0 && state("sdrplay.bw") >= 5000 && source->sampleRate() == 2e6);
        source->stop();
        t.radio.clear(); t.bandwidthMhz = 0.2;
    }
    // The RSPdx's HDR mode (issue #790): the tuner on the nearest HDR frequency with the low IF 1620 kHz plan, the stream shifted back to the
    // frequency asked for and decimated by the driver. The fake's constant samples sit at the tuner frequency: they arrive as a tone at (tuner - asked).
    {
        set("sdrplay.model", 4);
        std::vector<DeviceInfo> dx;
        native::listSdrplay(dx);
        CHECK(dx.size() == 3);
        if (dx.size() == 3) {
            auto hdr = native::makeSdrplay(dx[0]);
            TuneSettings h;
            h.centerHz = 89.5e3; h.sampleRate = 256e3; h.bandwidthMhz = 0.01; h.gainDb = 90; h.radio = {{"hdr", "1"}};   // DCF77, 12 kHz below
            double amp = 0;
            const double level = std::abs(cf32(0.5f, -0.25f));
            CHECK(hdr->start(h, ring, err));
            CHECK(state("sdrplay.fs") == 6e6 && state("sdrplay.if") == 1620 && state("sdrplay.bw") == 1536 && state("sdrplay.decim") == 0);
            CHECK(state("sdrplay.rf") == 135e3 && state("sdrplay.hdr") == 1 && hdr->sampleRate() == 500e3);
            CHECK(std::fabs(toneHz(ring, 500e3, amp) - 45.5e3) < 100 && std::fabs(amp - level) < 0.02);
            const double inits = state("sdrplay.inits");
            h.centerHz = 100e3;   // the same tuner frequency: only the shift moves
            CHECK(hdr->retune(h, err));
            CHECK(state("sdrplay.rf") == 135e3 && state("sdrplay.inits") == inits && std::fabs(toneHz(ring, 500e3, amp) - 35e3) < 100);
            h.centerHz = 1188e3;   // the next zone: the tuner moves, without a restart
            CHECK(hdr->retune(h, err));
            CHECK(state("sdrplay.rf") == 1125e3 && state("sdrplay.inits") == inits && std::fabs(toneHz(ring, 500e3, amp) + 63e3) < 100 && std::fabs(amp - level) < 0.02);
            h.gainDb = 0;   // the HDR mode's LNA table has 22 states (the normal one below 12 MHz has 19)
            CHECK(hdr->retune(h, err) && state("sdrplay.lna") == 21);
            h.radio["lnastate"] = "21";
            h.centerHz = 3e6;   // above 2 MHz: HDR off and the tuner on the frequency asked for; the plan stays, no restart
            CHECK(hdr->retune(h, err));
            CHECK(state("sdrplay.hdr") == 0 && state("sdrplay.rf") == 3e6 && state("sdrplay.lna") == 18 && state("sdrplay.inits") == inits);
            CHECK(std::fabs(toneHz(ring, 500e3, amp)) < 100);
            hdr->stop();
            h.radio = {{"hdr", "1"}}; h.centerHz = 10e6; h.sampleRate = 2e6; h.gainDb = 90;   // opened above 2 MHz: zero IF
            CHECK(hdr->start(h, ring, err));
            CHECK(state("sdrplay.if") == 0 && state("sdrplay.hdr") == 0 && hdr->sampleRate() == 2e6);
            const double before = state("sdrplay.inits");
            h.centerHz = 1e6;   // below 2 MHz: a restart onto the HDR plan (875 and 1125 kHz are as near: the lower one)
            err.clear();
            CHECK(hdr->retune(h, err));
            CHECK(state("sdrplay.inits") == before + 1 && state("sdrplay.fs") == 6e6 && state("sdrplay.rf") == 875e3 && state("sdrplay.hdr") == 1);
            CHECK(hdr->sampleRate() == 1e6 && err.find("only offers") != std::string::npos);   // 1 MS/s at most in HDR mode
            hdr->stop();
        }
        set("sdrplay.model", 3);
    }
    // A failed asynchronous Init must reach start(), and release the selection.
    set("sdrplay.initFail", 1);
    for (int detail : {0, 1, 2}) {   // empty details, a vendor message, and a null error-info pointer
        set("sdrplay.errorDetail", detail);
        CHECK(!source->start(t, ring, err));
        CHECK(err.find("did not start") != std::string::npos && state("sdrplay.selected") == 0);
        CHECK((err.find("vendor detail: sample rate rejected") != std::string::npos) == (detail == 1));
    }
    set("sdrplay.initFail", 0);
    CHECK(source->start(t, ring, err));
    set("sdrplay.initFail", 1);
    set("sdrplay.errorDetail", 1);
    t.sampleRate = 4e6;
    CHECK(!source->retune(t, err));
    CHECK(err.find("did not start") != std::string::npos && state("sdrplay.selected") == 0);
    CHECK(err.find("vendor detail: sample rate rejected") != std::string::npos);
    set("sdrplay.initFail", 0);
    set("sdrplay.errorDetail", 0);
    // An Init that returns success after the five-second deadline must still fail and release its stream/selection.
    for (bool restart : {false, true}) {
        if (restart) CHECK(source->start(t, ring, err));
        set("sdrplay.initDelayMs", 6000);
        const auto began = std::chrono::steady_clock::now();
        if (restart) { t.sampleRate = 2e6; CHECK(!source->retune(t, err)); }
        else CHECK(!source->start(t, ring, err));
        CHECK(std::chrono::steady_clock::now() - began >= std::chrono::seconds(5));
        CHECK(err.find("timed out waiting") != std::string::npos);
        CHECK(state("sdrplay.selected") == 0 && state("sdrplay.init") == 0);
        set("sdrplay.initDelayMs", 0);
    }
    CHECK(source->start(t, ring, err));
    ring.clear(); CHECK(samples(ring));
    source->stop();
    // A service that does not come back from releasing the radio (it left the bus): stop() returns all the same (#1101).
    CHECK(source->start(t, ring, err));
    set("sdrplay.releaseDelayMs", 9000);
    { const auto began = std::chrono::steady_clock::now(); source->stop(); CHECK(std::chrono::steady_clock::now() - began < std::chrono::seconds(7)); }
    std::this_thread::sleep_for(std::chrono::milliseconds(5500));   // the stuck call ends before the next part reads the state
    set("sdrplay.releaseDelayMs", 0);
    // Do not silently configure A if the API has no settings for selected tuner B.
    set("sdrplay.missingB", 1);
    source = native::makeSdrplay(devices[1]);
    CHECK(!source->start(t, ring, err));
    CHECK(err.find("no settings for tuner 2") != std::string::npos && state("sdrplay.selected") == 0);
    set("sdrplay.missingB", 0);
    set("sdrplay.slaveOnly", 1);
    devices.clear(); native::listSdrplay(devices);
    CHECK(devices.empty());
    std::cout << "sdrplay: " << failures << " failure(s)\n";
    // DLL is held by the driver until process exit on Windows; do not unload it under its static API object.
#ifndef _WIN32
    fs::remove(file); fs::remove(dir);
#endif
    return failures ? 1 : 0;
}
