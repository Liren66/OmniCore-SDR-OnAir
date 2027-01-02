// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The multiplex spectrum of the FM panel reaches 100 kHz: a second programme (SCA) on 92 kHz stands in it at its own place.
#include "dect2/fm/fm_rx.h"
#include <cmath>
#include <cstdio>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    for (double fs : {1.0e6, 2.048e6}) {
        FmReceiver rx;
        rx.setSilent(true);
        rx.configure(fs);
        std::vector<cf32> x((size_t)(fs * 0.05));
        double ph = 0, t = 0;
        for (int b = 0; b < 40; b++) {
            for (auto& v : x) {
                const double m = 0.4 * std::sin(2 * M_PI * 1000 * t) + 0.09 * std::sin(2 * M_PI * 19000 * t) + 0.1 * std::sin(2 * M_PI * 92000 * t);
                ph = std::remainder(ph + 2 * M_PI * 75e3 * m / fs, 2 * M_PI);
                v = cf32(0.5f * (float)std::cos(ph), 0.5f * (float)std::sin(ph));
                t += 1 / fs;
            }
            rx.feed(x.data(), x.size());
        }
        FmTelemetry tel; uint64_t seq = 0;
        rx.telemetry(tel, seq);
        const size_t n = tel.mpxDb.size();
        CHECK(n > 0 && tel.mpxMaxHz > 99000 && tel.mpxMaxHz <= 100000, "%.0f sps: spectrum to %.0f Hz", fs, tel.mpxMaxHz);
        if (!n) continue;
        size_t k = (size_t)(85000 / tel.mpxMaxHz * n);
        for (size_t i = k; i < n; i++) if (tel.mpxDb[i] > tel.mpxDb[k]) k = i;
        const double hz = tel.mpxMaxHz * k / n;
        CHECK(std::fabs(hz - 92000) < 300 && tel.mpxDb[k] > -26 && tel.mpxDb[k] < -16, "%.0f sps: the 92 kHz carrier is at %.0f Hz, %.1f dB", fs, hz, tel.mpxDb[k]);
    }
    if (fails) return 1;
    printf("fm_mpx_range OK\n");
    return 0;
}
