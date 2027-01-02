// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the HDZero receiver costs, as ratios to the general resampler with its long filter run over the same samples, timed in turn with it in the
// same program: its own resampler stage with a signal, and the whole of it on noise alone. The ratios say little about the machine and much about
// the code.
#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/hdzero/hdzero_rx.h"
#include "dect2/common/stable_random.h"
#include "dect2/common/stage_prof.h"
#include "dect2/dsp/exact_resampler.h"
#include "../common/test_util.h"
#include <algorithm>
#include <random>
using namespace dect2;
using namespace dect2::hdzero;

static double resampleSecs() {
    for (const auto& s : prof::stageProfSnapshot()) if (s.first == "hdzero.resample") return s.second.first;
    return 0;
}

// The clock the stages are timed with, for both sides. Windows has no fine CPU clock of a thread: there it is the wall clock, and more runs find one
// that nothing interrupted (its CPU times step by 15.6 ms, as long as a run of the resampler: run 53058670117 read 1.12 for 0.7).
static double secs() { return 1e-9 * (double)prof::threadCpuNs(); }
#ifdef _WIN32
static constexpr int kRuns = 15;
#else
static constexpr int kRuns = 5;
#endif

// The receiver's time (its resampler stage alone if stage) against the reference's, the smallest of kRuns runs of each; pictures: of the last run
static double cost(const std::vector<cf32>& x, double rate, bool stage, uint64_t& pictures) {
    double best = 1e9, ref = 1e9;
    std::vector<cf32> out;
    ExactResampler r;
    r.configure(rate, kWideRate);
    r.process(x.data(), 16384, out);   // builds the filter, outside the times
    for (int i = 0; i < kRuns; i++) {
        r.reset();
        double t0 = secs();
        for (size_t k = 0; k < x.size(); k += 16384) { out.clear(); r.process(&x[k], std::min<size_t>(16384, x.size() - k), out); }
        ref = std::min(ref, secs() - t0);
        Receiver rx(rate);
        const double before = resampleSecs();
        prof::stageProfEnable(stage);
        t0 = secs();
        for (size_t k = 0; k < x.size(); k += 16384) rx.push(&x[k], std::min<size_t>(16384, x.size() - k));
        best = std::min(best, stage ? resampleSecs() - before : secs() - t0);
        prof::stageProfEnable(false);
        pictures = rx.telemetry().pictures;
    }
    return best / ref;
}

int main() {
    GenConfig g;
    g.mode = ModeId::P720x60; g.rateHz = 30e6; g.snrDb = 25; g.offsetHz = 60e3; g.clockPpm = 20;
    Generator gen(g, [](uint64_t p, std::vector<uint8_t>& v) { for (size_t i = 0; i < v.size(); i++) v[i] = (uint8_t)((i * 7 + p * 3 + i / 11) & 15); });
    std::vector<cf32> x;
    for (int i = 0; i < 12; i++) gen.next(x);
    uint64_t pictures = 0, none = 0;
    const double signal = cost(x, g.rateHz, true, pictures);
    std::mt19937 rng(7);
    dect2::normal_distribution<float> gauss(0.f, 0.3f);
    x.resize((size_t)(0.4 * 30e6));
    for (cf32& v : x) v = cf32(gauss(rng), gauss(rng));
    const double idle = cost(x, 30e6, false, none);
    printf("  against the long resampler: its resampler stage with a signal %.2f, the receiver on noise %.2f\n", signal, idle);
    CHECK(pictures >= 9 && none == 0, "%d pictures of the signal, %d of noise", (int)pictures, (int)none);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 2;
#endif
    // the resampler stage: 0.69 to 0.85 on a Mac, 0.81 to 0.84 on Linux, 0.88 to 0.89 on Windows; with the long filter (the filter of before) 1.31, 1.07 to
    // 1.09 and 1.10 to 1.11. On noise 0.48 on a Mac, 5.9 with a new filter bank for every search
    CHECK(signal < 0.98, "with a signal the resampler stage costs %.2f of the long resampler", signal);
    CHECK(idle < 1.5 * room, "on noise the receiver costs %.2f of the resampler", idle);
    return testSummary("hdzero rx cost");
}
