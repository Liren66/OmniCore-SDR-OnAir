// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// First-adjacent cancellation: a strong neighbour 200 kHz (and 400 kHz) from the wanted station; RDS and the audio with the canceller on and off. A station alone must be
// untouched (nothing detected).
#include "dect2/fm/fm_gen.h"
#include "dect2/fm/fm_rx.h"
#include "../common/jobs.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <memory>
#include <string>
#include <vector>

using namespace dect2;
static std::atomic<int> fails{0};
using testjobs::jprintf;
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: "); jprintf(__VA_ARGS__); jprintf("\n"); fails++; } } while (0)

struct R { uint64_t groups; double audio; bool ps; float nDb; };

constexpr double kSecs = 10;
static FmGenConfig wantedConfig(double rate) {
    FmGenConfig w; w.rate = rate; w.cnrDb = 200; w.leftHz = w.rightHz = 1000; w.stereo = false; w.ps = "WANTED  "; w.pi = 0x7A11;
    return w;
}
// the wanted station and the noise: the same in every run at a rate
struct Air {
    double rate;
    std::vector<cf32> wanted, noise;
    explicit Air(double r) : rate(r) {
        FmGenerator(wantedConfig(rate)).generate((size_t)(kSecs * rate), wanted);
        std::mt19937 g(4); std::normal_distribution<float> gs(0, 0.7071f * (float)std::pow(10.0, -60.0 / 20));
        noise.resize(wanted.size());
        for (auto& v : noise) v = cf32(gs(g), gs(g));
    }
};
// a neighbour: the same in every run at its offset
static std::vector<cf32> neighbour(double rate, double offset, bool stereoN) {
    FmGenConfig n = wantedConfig(rate); n.cfoHz = offset; n.leftHz = 2300; n.rightHz = 700; n.stereo = stereoN; n.ps = "NEIGHBOR"; n.pi = 0x7B22; n.seed = 9;
    std::vector<cf32> b;
    FmGenerator(n).generate((size_t)(kSecs * rate), b);
    return b;
}

static R run(const Air& air, const std::vector<cf32>& b, double neighbourDb, bool on) {
    const float g = (float)std::pow(10.0, neighbourDb / 20);
    const double rate = air.rate;
    const std::vector<cf32>&a0 = air.wanted, &ns = air.noise;
    std::vector<cf32> a(a0.size());
    for (size_t i = 0; i < a.size(); i++) a[i] = a0[i] + (b[i] * g + ns[i]);
    FmReceiver rx; rx.setSilent(true); rx.setStereoMode(1); rx.configure(rate); rx.setStationFinder(false); rx.setNeighbourCancel(on);
    std::vector<float> audio;
    rx.setAudioTap([&](const float* l, const float*, size_t k) { audio.insert(audio.end(), l, l + k); });
    FmTelemetry t; uint64_t seq = 0;
    for (size_t i = 0; i < a.size(); i += 65536) { rx.feed(a.data() + i, std::min<size_t>(65536, a.size() - i)); FmTelemetry u; if (rx.telemetry(u, seq)) { seq = u.seq; t = u; } }
    double cr = 0, ci = 0, tot = 0; const size_t s0 = 96000;
    for (size_t i = s0; i < audio.size(); i++) { const double ph = 2 * M_PI * 1000 * (double)i / 48000; cr += audio[i] * std::cos(ph); ci += audio[i] * std::sin(ph); tot += audio[i] * audio[i]; }
    const double m = (double)(audio.size() - s0), tone = 2 * (cr * cr + ci * ci) / m / m, rest = std::max(tot / m - tone, 1e-12);
    return {t.rdsGroups, 10 * std::log10(tone / rest), t.psName == "WANTED  " && t.piCode == 0x7A11, t.neighbourDb};
}

int main(int argc, char** argv) {
    // --quick: the one operating point of the fast test tier; the whole sweep is labelled slow
    const bool quick = argc > 1 && std::string(argv[1]) == "--quick";
    const std::vector<double> offs = quick ? std::vector<double>{200e3} : std::vector<double>{200e3, -200e3};
    const std::vector<double> lvls = quick ? std::vector<double>{20.0} : std::vector<double>{0.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0};
    const std::vector<bool> sts = quick ? std::vector<bool>{false} : std::vector<bool>{false, true};
    double gain20 = 0;
    testjobs::Jobs jobs;
    const auto air = std::make_unique<Air>(2e6);
    for (double off : offs) for (bool st : sts) jobs.add([&, off, st] {
      const std::vector<cf32> nb = neighbour(2e6, off, st);
      for (double lvl : lvls) {
        const R a = run(*air, nb, lvl, false), b = run(*air, nb, lvl, true);
        jprintf("offset %+.0f kHz neighbour %+.0f dB %s: groups %3llu -> %3llu, audio %5.1f -> %5.1f dB, PS %d -> %d, level read %.1f dB\n", off / 1e3, lvl, st ? "stereo" : "mono  ", (unsigned long long)a.groups, (unsigned long long)b.groups, a.audio, b.audio, a.ps, b.ps, b.nDb);
        if (off == 200e3 && lvl == 20 && !st) gain20 = b.audio - a.audio;
        CHECK((double)b.groups >= 0.95 * (double)a.groups, "offset %.0f level %.0f: RDS fell (%llu -> %llu)", off, lvl, (unsigned long long)a.groups, (unsigned long long)b.groups);
      }
    });
    jobs.add([&] { const R a = run(*air, neighbour(2e6, 200e3, false), -200, true); CHECK(a.nDb == 0, "alone: a neighbour reported (%.1f)", a.nDb); });
    // fed at 500 kHz (the General receiver's stereo path), nothing to decimate: the channel filter must still keep a neighbour 12 dB up at
    // 200 kHz out, with the canceller on and off
    jobs.add([] {
      const Air slow(500e3);
      const std::vector<cf32> nb = neighbour(500e3, 200e3, false);
      for (bool on : {false, true}) {
        const R a = run(slow, nb, 12, on);
        jprintf("500 kHz input, neighbour +12 dB at +200 kHz, canceller %d: audio %5.1f dB, PS %d\n", (int)on, a.audio, a.ps);
        CHECK(a.audio >= 20, "500 kHz input, canceller %d: the neighbour took the sound (%.1f dB)", (int)on, a.audio);
      }
    });
    jobs.run();
    printf("audio gain at +200 kHz, +20 dB neighbour, mono: %.1f dB\n", gain20);
    printf(fails ? "FAILED %d\n" : "ok\n", fails.load());
    return fails ? 1 : 0;
}
