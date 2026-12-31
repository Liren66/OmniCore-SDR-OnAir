// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the HDZero receiver costs with a signal and on noise alone: processor time as a ratio to a long resampler run over the same samples,
// timed in turn with it in the same program. The ratio says little about the machine and much about the code.
#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/hdzero/hdzero_rx.h"
#include "dect2/common/stable_random.h"
#include "dect2/dsp/exact_resampler.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <random>
using namespace dect2;
using namespace dect2::hdzero;

// The receiver's time against the resampler's, the smallest of five runs of each; pictures: of the last run
static double cost(const std::vector<cf32>& x, double rate, uint64_t& pictures) {
    double best = 1e9, ref = 1e9;
    std::vector<cf32> out;
    for (int i = 0; i < 5; i++) {
        ExactResampler r;
        r.configure(rate, kWideRate);
        double t0 = threadCpuSecs();
        for (size_t k = 0; k < x.size(); k += 16384) { out.clear(); r.process(&x[k], std::min<size_t>(16384, x.size() - k), out); }
        ref = std::min(ref, threadCpuSecs() - t0);
        Receiver rx(rate);
        t0 = threadCpuSecs();
        for (size_t k = 0; k < x.size(); k += 16384) rx.push(&x[k], std::min<size_t>(16384, x.size() - k));
        best = std::min(best, threadCpuSecs() - t0);
        pictures = rx.telemetry().pictures;
    }
    return best / ref;
}

int main() {
    GenConfig g;
    g.mode = ModeId::P540x60; g.rateHz = 20e6; g.snrDb = 25; g.offsetHz = 60e3; g.clockPpm = 20;
    Generator gen(g, [](uint64_t p, std::vector<uint8_t>& v) { for (size_t i = 0; i < v.size(); i++) v[i] = (uint8_t)((i * 7 + p * 3 + i / 11) & 15); });
    std::vector<cf32> x;
    for (int i = 0; i < 12; i++) gen.next(x);
    uint64_t pictures = 0, none = 0;
    const double signal = cost(x, g.rateHz, pictures);
    std::mt19937 rng(7);
    dect2::normal_distribution<float> gauss(0.f, 0.3f);
    x.resize((size_t)(0.4 * 30e6));
    for (cf32& v : x) v = cf32(gauss(rng), gauss(rng));
    const double idle = cost(x, 30e6, none);
    printf("  the receiver costs %.2f of the resampler with a signal (20 Msps), %.2f on noise (30 Msps)\n", signal, idle);
    CHECK(pictures >= 9 && none == 0, "%d pictures of the signal, %d of noise", (int)pictures, (int)none);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    // on a Mac: 1.6 to 1.75 and 0.46; 1.9 to 2.1 and 5.7 with the long filter and a new filter bank for every search
    CHECK(signal < 1.82 * room, "with a signal the receiver costs %.2f of the resampler", signal);
    CHECK(idle < 1.5 * room, "on noise the receiver costs %.2f of the resampler", idle);
    return testSummary("hdzero rx cost");
}
