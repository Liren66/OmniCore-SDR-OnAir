// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PSK demodulator: a carrier that moves steadily (a satellite passing by). The loops are too narrow to follow a fast ramp at a low symbol
// rate, so the analysis must find the ramp and take it out: otherwise a higher order fits best (QPSK is locked as 8PSK, BPSK is tried as
// QPSK and never locks) and no frame arrives. The receiver then has to keep following the ramp.
#include "dect2/pskdsp/pskdsp.h"
#include "dect2/pskdsp/pskdsp_rx.h"
#include "dect2/pskdsp/pskdsp_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static PskdTelemetry receive(const std::vector<cf32>& s, double fs, double lead, double sigma, uint32_t seed, size_t block) {
    std::mt19937 r(seed);
    std::normal_distribution<float> nd(0.f, (float)sigma);
    PskdReceiver rx;
    rx.configure(fs);
    PskdSettings st;
    st.sync = "1ACFFC1D";
    rx.setSettings(st);
    const size_t n0 = (size_t)(lead * fs), all = n0 + s.size();
    std::vector<cf32> b;
    for (size_t i = 0; i < all; i += b.size()) {
        b.resize(std::min(block, all - i));
        for (size_t k = 0; k < b.size(); k++) {
            const float re = nd(r), im = nd(r);
            b[k] = cf32(re, im);
            if (i + k >= n0) b[k] += s[i + k - n0];
        }
        rx.feed(b.data(), b.size());
    }
    PskdTelemetry t;
    rx.telemetry(t, 0);
    return t;
}

int main() {
    const double fs = 100e3;
    struct Case { int order; double baud, esn0, ramp; uint64_t least; };   // 4 s hold 4.8 frames (BPSK) or 19.4 (QPSK)
    const Case cases[] = {{0, 1200, 12, 100, 2}, {0, 1200, 12, -200, 2}, {1, 2400, 15.5, 150, 10}, {1, 2400, 15.5, -300, 10}};
    for (const Case& c : cases) {
        SynthConfig g;
        g.modeOpt[0] = c.order; g.modeVal[0] = c.baud; g.modeVal[2] = c.ramp; g.cfoHz = 50; g.snrDb = 200;
        std::vector<cf32> s((size_t)(4 * fs));
        makePskdSynth(g, fs)->generate(s.data(), s.size());
        const double sigma = 0.25 * std::sqrt(fs / c.baud / std::pow(10.0, c.esn0 / 10) / 2);
        const char* name = c.order ? "QPSK" : "BPSK";
        int good = 0, right = 0;
        const int n = 12;
        for (int k = 0; k < n; k++) {
            const PskdTelemetry t = receive(s, fs, 0.08 * k, sigma, 300 + (uint32_t)k, 8192);
            good += t.state == 2 && t.syncs >= c.least;
            right += t.state == 2 && std::fabs(t.dopplerHzPerSec - c.ramp) < 0.15 * std::fabs(c.ramp);
        }
        printf("%s %.0f Bd at %+.0f Hz/s: %d of %d starts with frames, the ramp right in %d\n", name, c.baud, c.ramp, good, n, right);
        CHECK(good >= n - 2, "%s %.0f Bd at %+.0f Hz/s: only %d of %d starts with frames", name, c.baud, c.ramp, good, n);
        CHECK(right >= n - 2, "%s %.0f Bd at %+.0f Hz/s: the ramp right in only %d of %d", name, c.baud, c.ramp, right, n);
        // the size of the blocks fed must not matter
        const PskdTelemetry p = receive(s, fs, 0.3, sigma, 77, 1777), q = receive(s, fs, 0.3, sigma, 77, 30011);
        // (what is shown at the end was put together after the block that a quarter of a second ended in, so one may be a little ahead)
        const uint64_t from = std::max(p.bitsBase, q.bitsBase), to = std::min(p.bitsTotal, q.bitsTotal);
        CHECK(to > from + 3000, "%s: only %d bits", name, (int)to - (int)from);
        int differ = 0;
        for (uint64_t i = from; i < to; i++) differ += p.bits[(size_t)(i - p.bitsBase)] != q.bits[(size_t)(i - q.bitsBase)];
        CHECK(differ == 0, "%s: the block size changes %d bits", name, differ);
    }
    return testSummary("pskdsp_ramp");
}
