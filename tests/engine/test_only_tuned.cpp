// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Only the tuned channel" (#1061) in the engine. Off, and in a mode without a channel, the receiver gets the same samples as without the switch
// (a hash). On, a GSM-R or TETRA carrier 20 dB stronger beside the dial is no longer reported, the channel follows a retune, and Whole span and
// "decode everything" rest but keep their settings. "hash" prints the hash only (to compare two builds).
#include "dect2/engine/engine.h"
#include "dect2/engine/engine_testkit.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/gsmr/gsmr_gen.h"
#include "dect2/gsmr/gsmr_tel.h"
#include "dect2/tetra/tetra_gen.h"
#include "dect2/tetra/tetra_tel.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <random>
#include <string>
#include <vector>
using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

struct Recording {
    std::string path; double rate, centre;
    Recording(const char* name, const std::vector<cf32>& x, double r, double c)
        : path((std::filesystem::temp_directory_path() / (std::string("onair_only_") + name + "_" + std::to_string(std::random_device{}()) + ".cf32")).string()), rate(r), centre(c) {
        if (FILE* f = fopen(path.c_str(), "wb")) { fwrite(x.data(), sizeof(cf32), x.size(), f); fclose(f); }
    }
    ~Recording() { std::error_code ec; std::filesystem::remove(path, ec); }
    bool play(Engine& e, int std) const {
        DeviceInfo dev; dev.kind = DeviceInfo::File; dev.name = "only tuned test";
        TuneSettings t; t.sampleRate = rate; t.centerHz = centre;
        if (const ModeTuning* m = modeTuning(std)) t.bandwidthMhz = m->bandwidthMhz;
        FileOptions fo; fo.path = path; fo.format = FileFormat::CF32; fo.sampleRate = rate; fo.centreHz = centre; fo.loop = true;
        e.setStandard(std);
        return e.start(dev, t, fo);
    }
};

static void add(std::vector<cf32>& out, const std::vector<cf32>& x, double hz, double fs, float g) {
    if (out.size() < x.size()) out.resize(x.size());
    for (size_t i = 0; i < x.size(); i++) { const double p = 2 * M_PI * std::fmod(hz * (double)i / fs, 1.0); out[i] += x[i] * std::polar(g, (float)p); }
}
static void noise(std::vector<cf32>& x, float rms) {
    std::mt19937 g(3); std::normal_distribution<float> d(0, rms);
    for (auto& v : x) v += cf32(d(g), d(g));
}
static std::vector<cf32> twice(const std::vector<cf32>& x) {   // to twice the rate
    constexpr int H = 31;
    float h[2 * H + 1];
    for (int k = -H; k <= H; k++) h[k + H] = (float)((k ? std::sin(M_PI * k / 2) / (M_PI * k / 2) : 1.0) * (0.5 + 0.5 * std::cos(M_PI * k / (H + 1))));
    std::vector<cf32> y(2 * x.size());
    for (size_t i = 0; i < x.size(); i++) for (int k = 0; k <= 2 * H; k++) if (2 * i + (size_t)k < y.size()) y[2 * i + (size_t)k] += x[i] * h[k];
    return y;
}

static const int kPlugin = kPluginStdBase + 7;   // (the base itself is the Plugins row, which receives nothing)
static uint64_t samplesHash(const Recording& r, int sw) {   // sw: 0 never touched, 1 on (a plugin mode has no channel), 2 on and off again
    constexpr size_t kTake = 3000000;
    Engine e;
    std::atomic<size_t> got{0};
    uint64_t h = 1469598103934665603ull;
    e.setPluginSink([&](const float* iq, size_t n, double) {
        size_t g = got.load();
        for (size_t i = 0; i < n && g < kTake; i++, g++) { uint64_t v; std::memcpy(&v, iq + 2 * i, 8); h = (h ^ v) * 1099511628211ull; }
        got = g;
    });
    registerPluginTuning(kPlugin, "x", "x", 1, 6000, 100, r.rate, 0.2);
    if (sw) e.setOnlyTuned(true);
    if (sw == 2) e.setOnlyTuned(false);
    if (!r.play(e, kPlugin)) return 0;
    enginetest::waitFor(60, [&] { return got.load() >= kTake; });
    e.stop();
    return got.load() >= kTake ? h : 0;
}

// Until `secs` of signal have passed, and two seconds of the clock: ctest plays the recording as fast as it goes, and the reports come by the clock.
static double wall() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
struct Listen {
    const Engine& e; double secs, sig0 = enginetest::signalSecs(e), t0 = wall();
    bool over() const { return enginetest::signalSecs(e) - sig0 > secs && wall() - t0 > 2; }
};
struct Seen { bool dial = false, strong = false; };
static Seen gsmrCells(Engine& e, double secs) {   // which of the two cells appear in the next secs of signal
    e.gsmr().clearCells();
    const Listen l{e, secs};
    Seen s;
    enginetest::waitFor(90, [&] {
        GsmrTelemetry t;
        if (e.gsmr().telemetry(t, 0)) for (const auto& c : t.cells) { if (c.bsic < 0) continue; (c.bcc == 2 ? s.dial : s.strong) = true; }
        return l.over();
    });
    return s;
}
static Seen tetraCells(Engine& e, double centre, double secs) {
    e.tetra().clearCells();
    const Listen l{e, secs};
    Seen s;
    enginetest::waitFor(90, [&] {
        TetraTelemetry t;
        if (e.tetra().telemetry(t, 0)) for (const auto& c : t.cells) { const double o = c.freqHz > 1e8 ? c.freqHz - centre : c.freqHz; (std::fabs(o) < 100e3 ? s.dial : s.strong) = true; }
        return l.over();
    });
    return s;
}
static void settle(Engine& e) { const double t = enginetest::signalSecs(e); enginetest::waitFor(30, [&] { return enginetest::signalSecs(e) - t > 1.0; }); }

int main(int argc, char** argv) {
    const double gRate = 2 * gsmr::kNativeRate;
    std::vector<cf32> x;
    {
        GsmrCellCfg a = gsmrTestCell(1, 0), b = a;
        a.bcc = 2; b.bcc = 5; b.fn0 = 700;
        add(x, twice(gsmr::btsFrames(a, a.fn0, 306)), 0, gRate, 0.1f);
        add(x, twice(gsmr::btsFrames(b, b.fn0, 306)), 1e6, gRate, 1.f);
        noise(x, 0.0005f);
    }
    const Recording g("gsmr", x, gRate, kGsmrTestCentreHz);
    const uint64_t h0 = samplesHash(g, 0);
    printf("samples of the receiver: %016llx\n", (unsigned long long)h0);
    if (argc > 1) return h0 ? 0 : 1;
    CHECK(h0 && samplesHash(g, 1) == h0 && samplesHash(g, 2) == h0, "the switch changed the samples of a receiver it is off for");

    CHECK(Engine::onlyTunedSupported(41) && Engine::onlyTunedSupported(48) && Engine::onlyTunedSupported(2), "a mode with a channel has no switch");
    for (int m : {43, 44, 55, 57, 754, 784, kPlugin}) CHECK(!Engine::onlyTunedSupported(m), "mode %d has the switch", m);
    {
        Engine e;
        CHECK(!e.onlyTuned(), "on from the start");
        CHECK(g.play(e, 41), "the engine did not start");
        Seen s = gsmrCells(e, 6);
        printf("GSM-R, off: tuned %d, strong %d\n", s.dial, s.strong);
        if (!s.strong) {   // what the receiver says instead
            GsmrTelemetry t;
            e.gsmr().telemetry(t, 0);
            printf("  %s; mode %d, %.1f s of signal, level %.1f dB, %zu cells\n", gsmrSummary(t).c_str(), e.activeStandard(), t.timeSec, (double)t.levelDb, t.cells.size());
            for (const auto& c : t.cells) printf("  cell %.3f MHz: %.1f dB, BSIC %d, seen %d\n", c.freqHz / 1e6, (double)c.levelDb, c.bsic, (int)c.seen);
            for (const auto& v : t.events) printf("  %.1f s: %s\n", v.sec, v.text.c_str());
        }
        CHECK(s.strong, "off: the strong carrier is missing");
        e.setOnlyTuned(true); settle(e);
        s = gsmrCells(e, 6);
        printf("GSM-R, on: tuned %d, strong %d\n", s.dial, s.strong);
        CHECK(s.dial && !s.strong, "on: not the tuned carrier alone");
        e.setFileVfoHz(kGsmrTestCentreHz + 1e6); settle(e);
        s = gsmrCells(e, 6);
        printf("GSM-R, on, retuned: old %d, new %d\n", s.dial, s.strong);
        CHECK(!s.dial && s.strong, "the channel did not follow the dial");
        e.setFileVfoHz(kGsmrTestCentreHz); e.setOnlyTuned(false); settle(e);
        s = gsmrCells(e, 6);
        CHECK(s.strong, "off again: the strong carrier is missing");
        // the saved choices
        e.setWideVoice(true); e.setWideAll(true); e.setSmartCube(true);
        for (bool on : {true, false}) {
            e.setOnlyTuned(on); settle(e);
            CHECK(e.wideVoice() && e.wideAll() && e.smartCube(), "the switch changed a Whole span choice");
            if (on) { s = gsmrCells(e, 6); CHECK(s.dial && !s.strong, "\"decode everything\" kept the capture"); }
        }
        e.stop();
    }
    {
        const double rate = 2e6, centre = 392.5e6;
        SynthConfig sc; sc.snrDb = 50;
        auto syn = makeModeSynth(48, sc, rate);   // one cell, 87.5 kHz below its centre
        std::vector<cf32> one((size_t)(4.08 * rate)), y;
        syn->generate(one.data(), one.size());
        add(y, one, 87.5e3, rate, 0.1f);
        add(y, one, 87.5e3 + 500e3, rate, 1.f);
        const Recording t("tetra", y, rate, centre);
        Engine e;
        CHECK(t.play(e, 48), "the engine did not start");
        Seen s = tetraCells(e, centre, 8);
        printf("TETRA, off: tuned %d, strong %d\n", s.dial, s.strong);
        CHECK(s.strong, "off: the strong carrier is missing");
        e.setOnlyTuned(true); settle(e);
        s = tetraCells(e, centre, 8);
        printf("TETRA, on: tuned %d, strong %d\n", s.dial, s.strong);
        CHECK(s.dial && !s.strong, "on: not the tuned carrier alone");
        e.stop();
    }
    printf(fails ? "only tuned FAILED\n" : "only tuned passed\n");
    return fails ? 1 : 0;
}
