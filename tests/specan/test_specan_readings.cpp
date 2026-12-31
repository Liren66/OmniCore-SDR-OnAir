// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the analyser reports against the plain way to work it out (a general transform, SaStitcher, saRemoveSpurs and SaTraces, all in dB):
// the same levels, peak and average for every bin width, whatever the size of the blocks fed, and a burst of 10 us is always held.
#include "dect2/common/stable_random.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/specan/specan_dsp.h"
#include "dect2/specan/specan_res.h"
#include "dect2/specan/specan_rx.h"
#include "dect2/specan/specan_tel.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static double farthest(const std::vector<float>& a, const std::vector<float>& b) {
    if (a.size() != b.size() || a.empty()) return 1e9;
    double m = 0;
    for (size_t i = 0; i < a.size(); i++) m = std::max(m, (double)std::fabs(a[i] - b[i]));
    return m;
}

int main() {
    constexpr double kRate = 20e6, kLo = 100e6;
    std::mt19937 rng(11);
    dect2::normal_distribution<float> g(0, 0.003f);
    std::vector<cf32> x(1100000);
    for (size_t i = 0; i < x.size(); i++) {
        x[i] = cf32(g(rng), g(rng)) + cf32(0.05f, 0);                                               // noise and the spur at the centre
        const double a = std::fmod(0.61 * (double)i, 2 * M_PI);
        x[i] += cf32(0.1f * (float)std::cos(a), 0.1f * (float)std::sin(a));                          // a carrier
        if (i >= 777000 && i < 777200) x[i] += cf32(0.1f * (float)std::cos(2 * a), -0.1f * (float)std::sin(2 * a));   // 10 us
    }
    for (const double want : {1e6, 100e3, 150e3, 40e3, 9e3, 1e3, 100.0}) {
        SpecanReceiver rx;
        rx.configure(kRate); rx.setCenterHz(kLo); rx.setBinHz(want); rx.setAveraging(5);
        for (size_t i = 0; i < x.size();) { const size_t n = std::min<size_t>(1 + rng() % 30000, x.size() - i); rx.feed(&x[i], n); i += n; }
        SpecanTelemetry t;
        CHECK(rx.telemetry(t, 0), "no report at %.0f Hz", want);

        const int n = saPickRes(want, kRate, false).nfft;
        Fft fft(n);
        std::vector<float> win((size_t)n), pow((size_t)n);
        double sum = 0;
        for (int i = 0; i < n; i++) { win[(size_t)i] = 0.5f - 0.5f * std::cos(2 * M_PI * (i + 0.5) / n); sum += win[(size_t)i]; }
        SaStitcher st;
        st.setGrid(saMakeGrid(kLo - kRate / 2, kLo + kRate / 2, std::max(want, kRate / n)));
        SaTraces tr;
        tr.avgN = 5;
        std::vector<cf32> v((size_t)n);
        uint64_t sweeps = 0;
        for (size_t at = 0; at + 4 * (size_t)n <= x.size(); at += 4 * (size_t)n, sweeps++) {
            std::fill(pow.begin(), pow.end(), 0.f);
            for (int f = 0; f < 4; f++) {
                for (int i = 0; i < n; i++) v[(size_t)i] = x[at + (size_t)(f * n + i)] * win[(size_t)i];
                fft.forward(v.data());
                for (int i = 0; i < n; i++) pow[(size_t)((i + n / 2) % n)] += std::norm(v[(size_t)i]) * (float)(0.25 / (sum * sum));
            }
            st.beginSweep();
            st.add(kLo, kRate, pow.data(), (size_t)n, kRate * 0.375, 0);
            std::vector<float> db = st.finishDb();
            saRemoveSpurs(db, st.grid(), st.stepLos(), std::max(st.grid().binHz, 3 * kRate / n));
            tr.update(db);
        }
        const double a = farthest(t.live, tr.live), b = farthest(t.peak, tr.peak), c = farthest(t.avg, tr.avg);
        const size_t pk = (size_t)(std::max_element(tr.live.begin(), tr.live.end()) - tr.live.begin());
        printf("%7.0f Hz, transform of %5d: %llu sweeps, off by at most %.5f dB newest, %.5f peak, %.5f average\n", t.binHz, n, (unsigned long long)t.blocksOk, a, b, c);
        CHECK(t.blocksOk == sweeps && t.seq == sweeps, "%llu sweeps, not %llu", (unsigned long long)t.blocksOk, (unsigned long long)sweeps);
        CHECK(a < 0.02 && b < 0.02 && c < 0.02, "readings at %.0f Hz", want);
        CHECK(std::fabs(t.levelDb - tr.live[pk]) < 0.001 && t.peakHz == st.grid().centre(pk), "strongest bin %.1f dB at %.0f", t.levelDb, t.peakHz);
        CHECK(t.live[0] == -200 && t.peak[0] == -200 && t.avg[0] == -200, "a bin outside the step is empty");
    }
    {   // the bursts: 10 us anywhere in the samples stays in the peak trace
        int held = 0;
        for (int p = 0; p < 50; p++) {
            std::vector<cf32> y(x.size() / 8);
            const size_t at = rng() % (y.size() - 2048);
            for (size_t i = 0; i < y.size(); i++) {
                y[i] = cf32(g(rng), g(rng));
                if (i >= at && i < at + 200) { const double a = std::fmod(1.3 * (double)i, 2 * M_PI); y[i] += cf32(0.1f * (float)std::cos(a), 0.1f * (float)std::sin(a)); }
            }
            SpecanReceiver rx;
            rx.configure(kRate); rx.setCenterHz(kLo); rx.setBinHz(100e3);
            rx.feed(y.data(), y.size());
            SpecanTelemetry t;
            if (!rx.telemetry(t, 0)) continue;
            const size_t k = (size_t)((1.3 / (2 * M_PI) + 0.5) * kRate / t.binHz);
            held += std::max({t.peak[k - 1], t.peak[k], t.peak[k + 1]}) > t.peak[k - 30] + 6;
        }
        CHECK(held == 50, "%d of 50 bursts held", held);
    }
    return testSummary("specan readings");
}
