// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the two dearest parts of the analogue TV receiver cost: the vision channel (mixers and channel filter) at 10 and 20 Msps and the line comb of
// NTSC, against a chain of dependent products timed in the same program. The ratio says little about the machine and much about the code.
#include "../../core/src/atv/atv_front.h"
#include "dect2/atv/atv_comb.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <vector>
using namespace dect2;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.3) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static volatile float sink;

// ns for each input sample, the best of five
static double frontNs(double fs) {
    AtvFront f;
    f.configure(fs);
    f.setCarrier(-2.75e6);
    f.setSyncDetector(true);
    std::vector<cf32> x(AtvFront::kMaxBlock);
    for (size_t i = 0; i < x.size(); i++) x[i] = cf32((float)std::cos(0.7 * (double)i), (float)std::sin(0.7 * (double)i));
    double best = 1e9;
    for (int r = 0; r < 5; r++) {
        double n = 0;
        const double t0 = threadCpuSecs();
        double t = t0;
        while (t - t0 < 0.15) {
            for (int k = 0; k < 50; k++) { const size_t m = f.process(x.data(), x.size()); sink = f.v()[m - 1]; n += (double)x.size(); }
            t = threadCpuSecs();
        }
        best = std::min(best, (t - t0) / n * 1e9);
    }
    return best;
}

static double combNs() {
    const size_t n = 640;                                    // the samples of a line at 10 Msps, with the margins
    std::vector<float> ring(4096), prev(n), out(n);
    for (size_t i = 0; i < ring.size(); i++) ring[i] = 0.3f + 0.2f * (float)std::sin(2.25 * (double)i);
    double best = 1e9;
    for (int r = 0; r < 5; r++) {
        double done = 0;
        const double t0 = threadCpuSecs();
        double t = t0;
        while (t - t0 < 0.15) {
            for (int k = 0; k < 200; k++) {
                combPrevLine(ring.data(), ring.size() - 1, 100.0 + 0.37 * k, n, prev.data());
                ntscCombChroma(ring.data() + 735, prev.data(), ring.data() + 1400, out.data(), n);
                sink = out[n / 2]; done += (double)n;
            }
            t = threadCpuSecs();
        }
        best = std::min(best, (t - t0) / done * 1e9);
    }
    return best;
}

int main() {
    const double chain = chainNs();
    const double f10 = frontNs(10e6) / chain, f20 = frontNs(20e6) / chain, comb = combNs() / chain;
    printf("  one product %.2f ns; vision channel: %.1f products a sample at 10 Msps, %.1f at 20; line comb %.1f a sample\n", chain, f10, f20, comb);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(f10 < 9 * room, "the vision channel at 10 Msps costs %.1f products a sample", f10);
    CHECK(f20 < 9 * room, "the vision channel at 20 Msps costs %.1f products a sample", f20);
    CHECK(comb < 4.5 * room, "the line comb costs %.1f products a sample", comb);
    return testSummary("atv cost");
}
