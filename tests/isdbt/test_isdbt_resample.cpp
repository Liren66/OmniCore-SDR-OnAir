// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The resampler of the ISDB-T receiver at the signal's own rate, where 32 outputs share a row of taps: tones across the channel come out at the
// right times for any clock error it follows, whatever the sizes of the blocks, and the thinned output is every fourth sample of the whole one.
#include "dect2/isdbt/isdbt_resample.h"
#include "../common/test_util.h"
#include "dect2/isdbt/isdbt.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>
using namespace dect2;
using namespace dect2::isdbt;

static std::vector<cf32> run(const std::vector<cf32>& x, double ppm, size_t block, int thin) {
    TrackingResampler r;
    r.configure(kSampleRate, kSampleRate, false, true);
    r.scaleStep(1 + ppm * 1e-6);
    std::vector<cf32> y;
    for (size_t i = 0; i < x.size(); i += block) r.process(&x[i], std::min(block, x.size() - i), y, thin);
    return y;
}

int main() {
    for (double ppm : {0.0, 40.0, -40.0, 100.0, -100.0, 249.0, -249.0, 300.0}) {
        double worst = 0;
        for (double f : {-0.343, -0.21, 0.013, 0.17, 0.343}) {
            std::vector<cf32> x(60000);
            for (size_t i = 0; i < x.size(); i++) x[i] = cf32(std::polar(1.0, 2 * M_PI * std::remainder(f * (double)i, 1.0)));
            const std::vector<cf32> y = run(x, ppm, 2048, 1), z = run(x, ppm, 777, 1), q = run(x, ppm, 2048, 4);
            CHECK(y.size() > 59000 && z.size() == y.size() && q.size() >= y.size() / 4, "%.0f ppm: %zu, %zu and %zu samples", ppm, y.size(), z.size(), q.size());
            std::complex<double> gain = 0;
            double miss = 0, other = 0, thinned = 0, n = 0;
            for (int pass = 0; pass < 2; pass++) {
                for (size_t j = 100; j < y.size(); j++) {
                    const std::complex<double> turn = std::polar(1.0, -2 * M_PI * std::remainder(f * (double)j * (1 + ppm * 1e-6), 1.0)), v = std::complex<double>(y[j]) * turn;
                    if (pass == 0) { gain += v; n++; continue; }
                    miss += std::norm(v - gain); other += std::norm(y[j] - z[j]);
                    if (j % 4 == 0) thinned += 4 * std::norm(y[j] - q[j / 4]);
                }
                if (pass == 0) gain /= n;
            }
            worst = std::max({worst, miss / n, other / n, thinned / n});
        }
        printf("  %.0f ppm: errors %.1f dB\n", ppm, 10 * std::log10(worst + 1e-30));
        CHECK(worst < 1e-5, "%.0f ppm: errors of %.1f dB", ppm, 10 * std::log10(worst));
    }
    return testSummary("isdbt resample");
}
