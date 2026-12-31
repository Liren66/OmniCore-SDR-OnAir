// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Elektro-L and Arktika-M RDAS (30.72 Msym/s in 45 Msps) must stay cheap: with a signal the loops run on some of the symbols only, on noise
// the receiver takes short looks. Both are measured against a chain of products that each wait for the one before, timed in the same program,
// so the processor does not matter. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/wxsat/wxsat_gen.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
constexpr double kRate = 45e6, kLeast = 0.4;   // s of processor time in each measurement
// products an input sample
#ifdef __APPLE__
constexpr double kMostSignal = 6.6;   // measured: 3.5; with the loops on every symbol 10.5
constexpr double kMostNoise = 0.22;   // measured: 0.10; with whole looks only 0.44
#else
constexpr double kMostSignal = 20;    // the other compilers need two to five times more of the same chain
constexpr double kMostNoise = 0.8;
#endif

static double product() {   // seconds for one
    volatile float seed = 1.0000001f;
    const float m = seed;
    float v = 1;
    long n = 0;
    const double t0 = threadCpuSecs();
    double t = 0;
    while (t < kLeast) {
        for (int k = 0; k < 1000000; k++) v = v * m + 1e-9f;
        if (v > 1e6f) v = 1;
        n += 1000000;
        t = threadCpuSecs() - t0;
    }
    seed = v;
    return t / (double)n;
}

static double perSample(WxsatReceiver& rx, const std::vector<cf32>& x) {   // seconds
    double t = 0, n = 0;
    while (t < kLeast) {
        const double t0 = threadCpuSecs();
        for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
        t += threadCpuSecs() - t0;
        n += (double)x.size();
    }
    return t / n;
}

int main() {
    int fails = 0;
    std::vector<cf32> noise((size_t)1 << 22);
    std::mt19937 rng(5);
    normal_distribution<float> nd(0.f, 0.3f);
    for (auto& v : noise) v = cf32(nd(rng), nd(rng));
    for (int p : {(int)kWxElektroRdas, (int)kWxArktikaRdas}) {
        WxsatGenConfig g;
        g.profile = p; g.rate = kRate; g.snrDb = 9; g.cfoHz = 40e3; g.clockPpm = 10;
        WxsatGenerator gen(g);
        std::vector<cf32> x((size_t)(0.2 * kRate));
        gen.generate(x.data(), x.size());
        WxsatTelemetry t;
        WxsatReceiver rx(p);
        rx.configure(kRate);
        rx.feed(x.data(), x.size());
        rx.flush();
        rx.telemetry(t, 0);
        // 750 frames in 0.2 s, less the first ones
        if (t.blocksOk < 740) { printf("FAIL: %llu frames\n", (unsigned long long)t.blocksOk); fails++; }
        double signal = 1e9, idle = 1e9;
        WxsatReceiver quiet(p);
        quiet.configure(kRate);
        for (int k = 0; k < 3; k++) {   // the best of three: other programs run too
            const double one = product();
            signal = std::min(signal, perSample(rx, x) / one);
            idle = std::min(idle, perSample(quiet, noise) / one);
        }
        printf("%s: signal %.2f, noise %.3f products a sample, %llu frames in 0.2 s\n", wxProfile(p).id, signal, idle, (unsigned long long)t.blocksOk);
        if (cpuClockCoarse()) continue;
        if (signal > kMostSignal) { printf("FAIL: a signal costs more than %.1f\n", kMostSignal); fails++; }
        if (idle > kMostNoise) { printf("FAIL: noise costs more than %.2f\n", kMostNoise); fails++; }
    }
    return fails ? 1 : 0;
}
