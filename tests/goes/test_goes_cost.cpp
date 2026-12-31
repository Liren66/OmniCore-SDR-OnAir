// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES HRIT and GK-2A with a signal cost much less than a mixer and a matched filter that run on every sample, which is what the receiver was
// made of once. Measured against just those in the same program, so the processor does not matter. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/goes/goes_gen.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_tel.h"
#include "../common/cpu_time.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
// measured: 0.96, 0.94 and 0.35; the receiver that went sample by sample 4.0, 3.6 and 1.7
constexpr double kMostHrit = 2.2, kMostGoes = 2.0, kMostLrit = 0.95;

// a carrier turned in double precision and a filter of 41 taps, a sample at a time
static float reference(const std::vector<cf32>& x) {
    constexpr int kTaps = 41;
    float h[kTaps], re[2 * kTaps] = {}, im[2 * kTaps] = {}, out = 0;
    for (int k = 0; k < kTaps; k++) h[k] = 1.f / (float)(2 + std::abs(k - kTaps / 2));
    double c = 1, s = 0;
    const double dc = std::cos(0.01), ds = std::sin(0.01);
    int pos = 0;
    for (const cf32& v : x) {
        const double t = c * dc - s * ds;
        s = c * ds + s * dc; c = t;
        pos = (pos == 0 ? kTaps : pos) - 1;
        re[pos] = re[pos + kTaps] = v.real() * (float)c - v.imag() * (float)s;
        im[pos] = im[pos + kTaps] = v.real() * (float)s + v.imag() * (float)c;
        float a[4] = {}, b[4] = {};
        for (int k = 0; k < 40; k += 4) for (int j = 0; j < 4; j++) { a[j] += h[k + j] * re[pos + k + j]; b[j] += h[k + j] * im[pos + k + j]; }
        out += a[0] + a[1] + a[2] + a[3] + b[0] + b[1] + b[2] + b[3];
    }
    return out;
}

// CPU time of one call, over 0.4 s of it (Windows counts in steps of 16 ms)
template<class F> static double costOf(F&& f) {
    const double t0 = threadCpuSecs();
    int n = 0;
    double t = 0;
    do { f(); n++; t = threadCpuSecs() - t0; } while (t < 0.4);
    return t / n;
}

int main() {
    struct Link { const char* id; double rate, sym; bool qpsk; double most; };
    int fails = 0;
    for (const Link& l : {Link{"gk2ahrit", 1e7, 3e6, true, kMostHrit}, Link{"goes", 2.4e6, 927e3, false, kMostGoes}, Link{"gk2alrit", 2.4e6, 128e3, false, kMostLrit}}) {
        GoesGenConfig g;
        g.rate = l.rate; g.symbolRate = l.sym; g.qpsk = l.qpsk; g.snrDb = 12; g.cfoHz = 3000;
        GoesGenerator gen(g);
        GoesReceiver rx;
        rx.setSymbolRate(l.sym); rx.setQpsk(l.qpsk); rx.configure(l.rate);
        std::vector<cf32> x((size_t)1 << 22);
        gen.generate(x.data(), x.size());
        const auto feed = [&] { for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], 16384); };
        feed();
        volatile float keep = 0;
        const double cost = costOf(feed), ref = costOf([&] { keep = reference(x); });
        GoesTelemetry t;
        rx.telemetry(t, 0);
        printf("%s: %.2f of the reference, %llu frames\n", l.id, cost / ref, (unsigned long long)t.blocksOk);
        if (t.blocksOk < 15) { printf("FAIL: too few frames\n"); fails++; }
        if (cost > l.most * ref) { printf("FAIL: more than %.2f of the reference\n", l.most); fails++; }
    }
    return fails ? 1 : 0;
}
