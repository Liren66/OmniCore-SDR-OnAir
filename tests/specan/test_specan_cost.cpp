// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The spectrum analyser on a file of 20 Msps looks at every sample and must stay cheap: measured against a chain of products that depend on
// each other, timed in the same program, so the processor does not matter.
#include "dect2/common/stable_random.h"
#include "dect2/specan/specan_rx.h"
#include "dect2/specan/specan_tel.h"
#include "../common/cpu_time.h"
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#ifdef __APPLE__
constexpr double kRoom = 1;
#else
constexpr double kRoom = 4;   // other processors and compilers
#endif
// products per sample; measured here: 0.5 and 0.6, and 2.7 and 3.1 when every sweep was made in dB
constexpr double kMostCoarse = 1.1 * kRoom, kMostFine = 1.3 * kRoom;

// CPU time of one call, over at least 0.4 s of it (Windows counts in steps of 16 ms)
template <class F> static double costOf(F&& f) {
    const double t0 = threadCpuSecs();
    int n = 0;
    double t = 0;
    do { f(); n++; t = threadCpuSecs() - t0; } while (t < 0.4);
    return t / n;
}

int main() {
    std::mt19937 rng(5);
    dect2::normal_distribution<float> g(0, 0.01f);
    std::vector<cf32> x((size_t)1 << 21);
    for (auto& v : x) v = cf32(g(rng), g(rng));
    volatile float start = 1.0001f, keep = 0;
    const double product = costOf([&] {
        float v = start;
        const float k = start;
        for (int i = 0; i < 1 << 22; i++) v = v * k + 1e-9f > 2.f ? 1.f : v * k;
        keep = v;
    }) / (1 << 22);
    int fails = 0;
    for (const bool fine : {false, true}) {
        SpecanReceiver rx;
        rx.configure(20e6);
        rx.setBinHz(fine ? 5e3 : 100e3);
        SpecanTelemetry t;
        const double cost = costOf([&] {   // three reports in 0.1 s of signal, as the app asks for them
            for (size_t i = 0, k = 0; i < x.size(); i += 16384, k++) { rx.feed(&x[i], 16384); if (k % 40 == 0) rx.telemetry(t, 0); }
        }) / (double)x.size();
        const double r = cost / product, most = fine ? kMostFine : kMostCoarse;
        printf("bins of %.1f kHz: %.2f products a sample (at most %.2f), %llu sweeps\n", t.binHz / 1e3, r, most, (unsigned long long)t.blocksOk);
        if (t.blocksOk < 8 || t.live.size() != (size_t)(20e6 / t.binHz + 0.5)) { printf("FAIL: no sweeps\n"); fails++; }
        if (r > most) { printf("FAIL: too much work\n"); fails++; }
    }
    return fails ? 1 : 0;
}
