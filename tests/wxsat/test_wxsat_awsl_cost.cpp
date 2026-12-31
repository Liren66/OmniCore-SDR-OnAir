// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AWS L-band and MSG raw must stay cheap on noise: a coarse power spectrum decides whether the matched filters of the search run at all.
// Measured against a chain of products that each wait for the one before, timed in the same program, so the processor does not matter.
// The spectrum must not cost a weak signal: one just over the weakest that decodes is received after the noise, at the edge of the range too,
// and at a rate that the signal fills. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/wxsat/wxsat_gen.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
constexpr double kLeast = 0.4;   // s of processor time in each measurement
// products an input sample
#ifdef __APPLE__
constexpr double kMostAws = 0.85, kMostMsg = 0.75;   // measured: 0.41 and 0.35; with the filters in every look 4.2 and 1.56
#else
constexpr double kMostAws = 3.4, kMostMsg = 3.0;   // the other compilers need more of the same chain
#endif

static double product() {   // seconds for one
    volatile float seed = 1.0000001f;
    const float m = seed;
    float v = 1;
    double n = 0, t = 0;
    const double t0 = threadCpuSecs();
    while (t < kLeast) {
        for (int k = 0; k < 1000000; k++) v = v * m + 1e-9f;
        if (v > 1e6f) v = 1;
        n += 1000000;
        t = threadCpuSecs() - t0;
    }
    seed = v;
    return t / n;
}

static double perSample(WxsatReceiver& rx, const std::vector<cf32>& x) {   // seconds
    double t = 0, n = 0;
    const double t0 = threadCpuSecs();
    while (t < kLeast) {
        for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
        n += (double)x.size();
        t = threadCpuSecs() - t0;
    }
    return t / n;
}

static std::vector<cf32> noiseOf(size_t n, double sigma, uint32_t seed) {
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> nd(0.f, (float)sigma);
    std::vector<cf32> v(n);
    for (auto& x : v) { const float a = nd(rng), b = nd(rng); x = cf32(a, b); }
    return v;
}

int main() {
    int fails = 0;
    const std::vector<cf32> noise = noiseOf((size_t)1 << 22, 0.3, 5);
    for (const int p : {(int)kWxAws, (int)kWxMsgRaw}) {
        const char* id = wxProfile(p).id;
        const double most = p == kWxAws ? kMostAws : kMostMsg;
        WxsatReceiver quiet(p);
        quiet.configure(6e6);
        double idle = 1e9;
        for (int k = 0; k < 3; k++) { const double one = product(); idle = std::min(idle, perSample(quiet, noise) / one); }   // the best of three: other programs run too
        printf("%s: noise %.3f products a sample\n", id, idle);
        if (!cpuClockCoarse() && idle > most) { printf("FAIL: more than %.2f\n", most); fails++; }

        struct Weak { double rate, cfo; };
        for (const Weak& w : {Weak{6e6, 0}, Weak{6e6, 660e3}, Weak{6e6, -660e3}, Weak{wxProfile(p).minRate, 20e3}, Weak{16e6, 300e3}}) {
            WxsatGenConfig g;
            g.profile = p; g.rate = w.rate; g.snrDb = 3; g.cfoHz = w.cfo; g.clockPpm = 10;
            std::vector<cf32> v = noiseOf((size_t)(0.25 * w.rate), 0.4 / std::sqrt(2 * std::pow(10.0, 0.3) * wxProfile(p).symbolRate / w.rate), 7);
            const size_t start = v.size(), len = (size_t)(0.2 * w.rate);
            WxsatGenerator gen(g);
            v.resize(start + len);
            gen.generate(&v[start], len);
            WxsatReceiver rx(p);
            rx.configure(w.rate);
            rx.feed(v.data(), v.size());
            rx.flush();
            WxsatTelemetry t;
            rx.telemetry(t, 0);
            const int whole = (int)(0.2 * wxProfile(p).symbolRate / (wxsat::kAwsCadu * 8));
            printf("  %.1f Msps, %.0f kHz off, 3 dB: %llu frames of about %d\n", w.rate / 1e6, w.cfo / 1e3, (unsigned long long)t.blocksOk, whole);
            if ((double)t.blocksOk < 0.7 * whole) { printf("FAIL: the signal was lost\n"); fails++; }
        }
    }
    return fails ? 1 : 0;
}
