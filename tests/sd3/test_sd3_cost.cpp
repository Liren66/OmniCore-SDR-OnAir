// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The satellite receiver with a signal costs less than a carrier loop and a matched filter that run on every sample would, which is what it was
// made of once. Measured against just those in the same program, so the processor does not matter. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/sd3/sd3_gen.h"
#include "dect2/sd3/sd3_rx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
constexpr double kMost = 0.55;   // measured: 0.22 to 0.29; the receiver that went sample by sample 0.93 to 1.25

// a carrier turned by libm's sine and cosine and a filter of 27 taps, a sample at a time
static double reference(const std::vector<cf32>& x) {
    float h[27];
    for (int k = 0; k < 27; k++) h[k] = 1.f / (float)(2 + std::abs(k - 13));
    std::vector<float> re(54), im(54);
    double phase = 0;
    volatile float out = 0;
    size_t pos = 0;
    const double t0 = threadCpuSecs();
    for (const cf32& v : x) {
        const cf32 y = v * cf32((float)std::cos(phase), (float)-std::sin(phase));
        pos = (pos == 0 ? 27 : pos) - 1;
        re[pos] = re[pos + 27] = y.real(); im[pos] = im[pos + 27] = y.imag();
        float a[4] = {}, b[4] = {};
        for (int k = 0; k < 24; k += 4) for (int j = 0; j < 4; j++) { a[j] += h[k + j] * re[pos + (size_t)(k + j)]; b[j] += h[k + j] * im[pos + (size_t)(k + j)]; }
        out = a[0] + a[1] + a[2] + a[3] + b[0] + b[1] + b[2] + b[3];
        phase += 0.01 + 1e-9 * (double)out;
        if (phase > 6.283185307179586) phase -= 6.283185307179586;
    }
    return threadCpuSecs() - t0;
}

int main() {
    if (cpuClockCoarse()) { printf("skipped: no fine clock\n"); return 0; }
    int fails = 0;
    for (int p : {kSd3Sband, kSd3Cdas, kSd3GoesSd}) {
        Sd3GenConfig g;
        g.profile = p; g.rate = sd3Profile(p).sampleRate; g.snrDb = 16; g.cfoHz = 3000; g.clockPpm = 10;
        Sd3Generator gen(g);
        Sd3Receiver rx(p);
        rx.configure(g.rate);
        std::vector<cf32> x((size_t)1 << 20);
        double cost = 1e9, ref = 1e9;
        for (int k = 0; k < 6; k++) {   // the best of five: other programs run too
            gen.generate(x.data(), x.size());
            const double t0 = threadCpuSecs();
            for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], 16384);
            if (k > 0) { cost = std::min(cost, threadCpuSecs() - t0); ref = std::min(ref, reference(x)); }
        }
        rx.flush();
        Sd3Telemetry t;
        rx.telemetry(t, 0);
        printf("%s: %.2f of the reference, %llu frames\n", sd3Profile(p).id, cost / ref, (unsigned long long)t.blocksOk);
        if (t.blocksOk < 100) { printf("FAIL: too few frames\n"); fails++; }
        if (cost > kMost * ref) { printf("FAIL: more than %.2f of the reference\n", kMost); fails++; }
    }
    return fails ? 1 : 0;
}
