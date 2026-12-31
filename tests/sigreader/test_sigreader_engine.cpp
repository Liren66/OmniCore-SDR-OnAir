// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader through the engine: each test signal of the synthetic source is read, noise claims nothing, a retune starts
// over and keeps the list, Clear empties it; the synth starts and stops at once.
#include "dect2/engine/engine.h"
#include "dect2/sigreader/sigreader_gen.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

using namespace dect2;
using Clock = std::chrono::steady_clock;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static double secondsSince(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

struct Run {
    Engine e;
    DeviceInfo dev;
    TuneSettings t;
    RxTelemetry r;
    uint64_t seq = 0;
    Run(int which, double snrDb) {
        const ModeTuning mt = sigReaderTuning();
        dev.kind = DeviceInfo::Synthetic;
        t.centerHz = mt.defMhz * 1e6; t.bandwidthMhz = mt.bandwidthMhz; t.sampleRate = 96000;
        t.synth.mode = mt.stdMode; t.synth.modeOpt[0] = which; t.synth.snrDb = snrDb;
        e.setStandard(mt.stdMode);
    }
    bool start() {
        const auto t0 = Clock::now();
        const bool ok = e.start(dev, t, FileOptions{});
        CHECK(ok, "the engine did not start (%s)", e.startError().c_str());
        CHECK(secondsSince(t0) < 2.0, "start took %.1f s", secondsSince(t0));
        return ok;
    }
    void stop() {
        const auto t0 = Clock::now();
        e.stop();
        CHECK(secondsSince(t0) < 1.0, "stop took %.1f s", secondsSince(t0));
    }
    const SigReaderTelemetry& tel() const { return r.sigreader; }
    template <class P> bool until(double sec, P done) {
        const auto t0 = Clock::now();
        while (secondsSince(t0) < sec) {
            if (e.latestRx(r, seq)) seq = r.seq;
            if (done()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }
};

static void reads(int which, sigreader::Family family, double rate) {
    Run run(which, which == sigreader::gen::TestSignal::Bursts ? 20 : 25);
    // the user sets the channel as wide as the signal
    run.t.bandwidthMhz = sigreader::gen::TestSignal((sigreader::gen::TestSignal::Which)which, 96000).widthHz() / 1e6;
    if (!run.start()) return;
    const bool ok = run.until(30, [&] { return run.tel().dataValid && run.tel().read.family == family && (which != sigreader::gen::TestSignal::Teletype || run.tel().read.text.find("STATION") != std::string::npos); });
    const SigReaderTelemetry& z = run.tel();
    CHECK(ok, "signal %d: state %d, family %s, valid %d", which, z.state, sigreader::familyName(z.read.family), z.dataValid);
    CHECK(run.r.standard == 916 && std::fabs(z.read.symbolRate - rate) < 0.02 * rate && z.snrDb > 5, "signal %d: standard %d, %.1f Bd, SNR %.1f", which, run.r.standard, z.read.symbolRate, z.snrDb);
    std::printf("signal %d: %s, %.1f Bd, SNR %.1f dB, '%.40s', %zu frames, frame %d bits, after %.1f s\n", which, sigreader::familyName(z.read.family), z.read.symbolRate,
                z.snrDb, z.read.text.c_str(), z.read.frames.size(), z.read.frameBits, z.read.timeSec);
    if (which == sigreader::gen::TestSignal::Teletype) CHECK(z.read.text.find("STATION") != std::string::npos, "text '%s'", z.read.text.c_str());
    if (which == sigreader::gen::TestSignal::Frames) CHECK(z.read.frameBits == 256, "frame of %d bits", z.read.frameBits);
    if (which == sigreader::gen::TestSignal::Packet) {
        CHECK(run.until(20, [&] { return run.tel().blocksOk >= 4; }), "%llu frames", (unsigned long long)run.tel().blocksOk);
        size_t n = 0;
        for (const SigReaderResult& x : run.tel().results) n += x.frame && x.code == "CRC-16" && !x.text.empty();
        CHECK(n == run.tel().blocksOk, "%zu frame results for %llu frames", n, (unsigned long long)run.tel().blocksOk);
        // The tests play the signal many times faster than it is sent (DECT2_NOPACE), so it is read again, and the list filled again, within
        // milliseconds: looked at here is what must hold afterwards, not the moment in between.
        // A retune starts over: the signal that was being read goes to the list, and what was read stays.
        const auto listed = [&] { size_t k = 0; for (const SigReaderResult& x : run.tel().results) k += !x.frame && x.keying == sigreader::familyName(family); return k; };
        TuneSettings t = run.t;
        t.centerHz += 30000;
        const double before = run.tel().read.timeSec;
        const size_t had = listed();
        CHECK(run.e.retune(t), "retune");
        CHECK(run.until(5, [&] { return listed() > had; }), "the signal is not listed after a retune: %zu, before %zu", listed(), had);
        CHECK(run.tel().results.size() > n && run.tel().read.timeSec >= before, "%zu results after a retune", run.tel().results.size());
        // a new bandwidth alone reaches the receiver
        t.bandwidthMhz = 0.0031;
        CHECK(run.e.retune(t), "bandwidth");
        CHECK(run.until(5, [&] { return std::fabs(run.tel().widthHz - 3100) < 1; }), "width %.0f Hz", run.tel().widthHz);
        // Clear: no frame listed before it is left, and the count starts again
        double newest = 0;
        for (const SigReaderResult& x : run.tel().results) if (x.frame) newest = std::max(newest, x.timeSec);
        const double seen = run.tel().read.timeSec;
        run.e.clearResults(917);
        const auto old = [&] { size_t k = 0; for (const SigReaderResult& x : run.tel().results) k += x.frame && x.timeSec <= newest; return k; };
        const auto frames = [&] { size_t k = 0; for (const SigReaderResult& x : run.tel().results) k += x.frame; return k; };
        CHECK(run.until(5, [&] { return run.tel().read.timeSec > seen && old() == 0; }), "%zu results from before Clear", old());
        CHECK(run.tel().results.size() >= kSigReaderResults || frames() == run.tel().blocksOk, "%zu frames listed, %llu counted after Clear", frames(), (unsigned long long)run.tel().blocksOk);
    }
    // a signal still being read at the final stop is kept in the results (asked of the receiver: a stopped engine publishes nothing more)
    if (which == sigreader::gen::TestSignal::Teletype) {
        const auto listed = [&] {
            SigReaderTelemetry k;
            size_t n = 0;
            if (run.e.sigReader().telemetry(k, 0)) for (const SigReaderResult& x : k.results) n += !x.frame;
            return n;
        };
        CHECK(listed() == 0, "%zu signals listed while still reading", listed());
        run.stop();
        CHECK(listed() == 1, "%zu signals listed after the stop", listed());
        return;
    }
    run.stop();
}

// the radio's offset follows the width, so the DC spike stays outside the band, also when only the width changes
static void offsets() {
    Run run(sigreader::gen::TestSignal::Teletype, 25);
    run.t.sampleRate = 500000;
    run.t.bandwidthMhz = 0.2;
    if (!run.start()) return;
    const auto at = [&](double widthHz, double offHz) {
        run.t.bandwidthMhz = widthHz / 1e6;
        CHECK(run.e.retune(run.t), "retune to %.0f Hz", widthHz);
        const bool ok = run.until(5, [&] { return std::fabs(run.tel().widthHz - widthHz) < 1 && std::fabs(run.tel().offsetHz + offHz) < 1; });
        CHECK(ok, "width %.0f: the receiver has offset %.0f Hz, wanted %.0f", widthHz, run.tel().offsetHz, -offHz);
        const double radio = run.e.captureCentreHz() - run.t.centerHz;
        CHECK(std::fabs(radio - offHz) < 1 && radio >= widthHz / 2 + 5000, "width %.0f: the radio is %.0f Hz above the dial", widthHz, radio);
    };
    at(200000, 120000);
    at(100000, 60000);
    at(sigreader::gen::TestSignal(sigreader::gen::TestSignal::Teletype, 96000).widthHz(), 50000);
    // the test signal moved with the radio: it is read where the dial is
    CHECK(run.until(30, [&] { return run.tel().read.text.find("STATION") != std::string::npos; }), "not read after the offset changed: state %d", run.tel().state);
    CHECK(std::fabs(run.tel().cfoHz) < 1000, "carrier %.0f Hz from the dial", run.tel().cfoHz);
    run.stop();
}

static void noise() {
    Run run(0, -60);
    if (!run.start()) return;
    bool claimed = false;
    run.until(15, [&] { claimed = claimed || run.tel().state == 2 || run.tel().dataValid; return claimed; });
    CHECK(!claimed && run.tel().seq > 10 && run.tel().results.empty(), "noise: state %d, %llu looks, %zu results", run.tel().state, (unsigned long long)run.tel().seq, run.tel().results.size());
    run.stop();
}

int main() {
    const ModeTuning mt = sigReaderTuning();
    CHECK(mt.stdMode == 917 && modeTuning(917) && modeTuningById("sigreader") && modeTuningById("sigreader")->stdMode == 917, "tuning table");
    using F = sigreader::Family;
    using W = sigreader::gen::TestSignal;
    reads(W::Teletype, F::Fsk2, 50);
    reads(W::Packet, F::Fsk2, 1200);
    reads(W::Frames, F::Qpsk, 4800);
    reads(W::Bursts, F::Fsk2, 4800);
    offsets();
    noise();
    std::printf(fails ? "sigreader engine: %d FAILED\n" : "sigreader engine: all passed\n", fails);
    return fails ? 1 : 0;
}
