// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The vector loops of the ionospheric sounder receiver (iono_fast.h) against plain ones: the power spectrum of a detector frame, the window and
// its handling of samples that are not finite, the dechirp's phase over a whole sweep of three minutes; and what the receiver costs on noise.
#include "dect2/iono/iono_dechirp.h"
#include "dect2/iono/iono_dsp.h"
#include "dect2/iono/iono_fast.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

int main() {
    std::mt19937 rng(5);
    dect2::normal_distribution<float> nd(0.f, 0.14f);
    std::vector<cf32> noise(1 << 18);
    for (auto& v : noise) v = {nd(rng), nd(rng)};

    for (int n = 256; n <= 65536; n *= 2) {
        std::vector<float> win((size_t)n), re((size_t)n), im((size_t)n), pw((size_t)n), top((size_t)(n / iono::kPeakBlock));
        std::vector<cf32> x(noise.begin(), noise.begin() + n);
        const float inf = std::numeric_limits<float>::infinity();
        x[3] = {inf, 1}; x[(size_t)n - 1] = {1, std::nanf("")};
        for (int i = 0; i < n; i++) win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * M_PI * i / n));
        const size_t cut = (size_t)n / 3;        // in two parts, as blocks of any length bring it
        const double got = iono::windowSplit(x.data(), win.data(), cut, re.data(), im.data()) +
                           iono::windowSplit(x.data() + cut, win.data() + cut, (size_t)n - cut, re.data() + cut, im.data() + cut);
        x[3] = x[(size_t)n - 1] = 0;
        double want = 0;
        for (int i = 0; i < n; i++) { want += std::norm(x[(size_t)i]); x[(size_t)i] *= win[(size_t)i]; }
        CHECK(std::fabs(got - want) < 1e-5 * want, "%d points: power %g, want %g", n, got, want);
        Fft(n).forward(x.data());
        iono::PowerSpectrum(n).run(re.data(), im.data(), pw.data(), top.data());
        double mean = 0, worst = 0;
        for (const auto& v : x) mean += std::norm(v) / n;
        for (int j = 0; j < n; j++) worst = std::max(worst, std::fabs((double)pw[(size_t)j] - std::norm(x[(size_t)((j + n / 2) % n)])));
        CHECK(worst < 2e-5 * mean, "%d points: a bin is off by %g of the mean", n, worst / mean);
        for (int b = 0; b < n / iono::kPeakBlock; b++) {
            const float* p = pw.data() + b * iono::kPeakBlock;
            CHECK(top[(size_t)b] == *std::max_element(p, p + iono::kPeakBlock), "%d points: block %d", n, b);
        }
    }

    {   // the phasor after every 15625 samples of 180 s at 20 Msps (100 kHz/s) against the phase computed from the time
        const double fs = 20e6, r = 100e3, f0 = -9e6;
        const iono::ChirpSteps st(std::polar(1.0, -2 * M_PI * r / (fs * fs)));
        iono::cd z = 1.0, sum = 0;
        double worst = 0;
        uint64_t g = 0;
        for (int k = 0; k < 230400; k++) {
            iono::cd w = std::polar(1.0, -2 * M_PI * (f0 + r * ((double)g / fs)) / fs);
            z /= std::abs(z);
            iono::dechirpFast(noise.data(), 15625, z, w, st, sum);
            g += 15625;
            // turns: f0 g / fs + r g (g - 1) / (2 fs^2), in whole numbers of 1 / (2 fs^2 / r) = 1 / 8e9
            const uint64_t M = 8000000000ull, turns = (g * (g - 1) % M + M - (uint64_t)(2 * -f0 * (fs / r)) * g % M) % M;
            const iono::cd ref = std::polar(1.0, -2 * M_PI * ((double)turns / 8e9));
            worst = std::max(worst, std::abs(z - ref));
        }
        printf("  phase over 180 s: off by %.2g rad at most\n", worst);
        CHECK(worst < 1e-4, "the phase drifts by %g rad", worst);
        for (double rate : {250e3, 20e6}) {      // and the sums, at the fastest sweep
            const iono::cd dw = std::polar(1.0, -2 * M_PI * 500e3 / (rate * rate));
            iono::cd za = 1.0, zb = 1.0, wa = std::polar(1.0, 0.4), wb = wa, a = 0, b = 0;
            iono::dechirpScalar(noise.data(), 3125, za, wa, dw, a);
            iono::dechirpFast(noise.data(), 3125, zb, wb, iono::ChirpSteps(dw), b);
            CHECK(std::abs(a - b) < 1e-4 * 0.2 * std::sqrt(3125.0) && std::abs(za - zb) < 1e-9, "%.0f sps: sums differ by %g", rate, std::abs(a - b));
        }
    }

    {   // the cost on noise at 20 Msps (it was 4.5 to 6 times, now about 1), in units of the plain dechirp loop over the same samples (the fastest of five rounds of each)
        iono::Processor p;
        p.configure(20e6, 10e6, 0);
        double tRx = 1e9, tRef = 1e9;
        iono::cd z = 1.0, w = std::polar(1.0, 0.3), acc = 0;
        for (int round = 0; round < 5; round++) {
            // each for a quarter of a second at least: Windows counts this time in steps of 15.6 ms (3 steps against 1 read as 3.00 times)
            auto cost = [](auto&& work) {
                const double from = threadCpuSecs();
                double t = 0;
                int n = 0;
                do { for (int k = 0; k < 40; k++) work(); n++; t = threadCpuSecs() - from; } while (t < 0.25);
                return t / n;
            };
            tRx = std::min(tRx, cost([&] { p.feed(noise.data(), noise.size()); }));
            tRef = std::min(tRef, cost([&] { iono::dechirpScalar(noise.data(), noise.size(), z, w, iono::cd(1.0), acc); }));
        }
        printf("  noise at 20 Msps: %.3f of a core, %.2f x the plain loop\n", tRx / (40 * (double)noise.size() / 20e6), tRx / tRef);
        CHECK(std::isfinite(std::abs(acc)), "the plain loop");
        CHECK(tRx < 2.2 * tRef, "the receiver costs %.2f x the plain loop", tRx / tRef);
    }
    printf(fails ? "iono fast: %d FAILED\n" : "iono fast: all passed\n", fails);
    return fails ? 1 : 0;
}
