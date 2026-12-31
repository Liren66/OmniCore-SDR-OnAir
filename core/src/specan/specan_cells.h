// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Two pieces that the analyser needs in dB and in power, or sample by sample and as a table: which transform bins make a grid bin, and the
// removal of the radio's own spur at a step's centre.
#pragma once
#include "dect2/specan/specan_dsp.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace dect2 {

// f(k, i0, i1) for each grid bin k that a step covers: the transform bins i0 .. i1 whose centre is inside it, or the nearest one when the
// transform is coarser than the grid
template <class F>
inline void saStepCells(const SaGrid& g, double lo, double rate, size_t n, double usableHz, double dcGapHz, F&& f) {
    const double fb = rate / (double)n;                 // transform bin width
    const double f0 = lo - rate / 2;                    // left edge of transform bin 0
    usableHz = std::min(usableHz, rate / 2);
    const long k0 = std::max(0L, g.index(lo - usableHz));
    const long k1 = std::min((long)g.bins - 1, g.index(lo + usableHz));
    for (long k = k0; k <= k1; k++) {
        const double a = g.loHz + k * g.binHz, b = a + g.binHz, c = (a + b) / 2;
        if (std::fabs(c - lo) > usableHz || std::fabs(c - lo) < dcGapHz) continue;
        long i0 = (long)-ifloor(-((a - f0) / fb - 0.5)), i1 = (long)ifloor((b - f0) / fb - 0.5 - 1e-9);
        if (i1 < i0) i0 = i1 = (long)ifloor((c - f0) / fb);
        i0 = std::max(0L, i0); i1 = std::min((long)n - 1, i1);
        if (i1 < i0) continue;
        f((size_t)k, (size_t)i0, (size_t)i1);
    }
}

// See saRemoveSpurs. empty: a bin at or below it has no data; limit(median): what a bin may have
template <class L>
inline int saSpurs(float* v, long n, const SaGrid& g, const std::vector<double>& los, double widthHz, float empty, L&& limit) {
    int changed = 0;
    const long w = std::max(1L, (long)std::ceil(widthHz / g.binHz));
    float few[32];                                      // the usual width needs 10
    std::vector<float> many;
    float* nb = few;
    if (2 * w + 4 > 32) { many.resize((size_t)(2 * w + 4)); nb = many.data(); }
    for (double lo : los) {
        const long c = g.index(lo);
        if (c < -w || c >= n + w) continue;
        size_t m = 0;
        for (long j = std::max(0L, c - 2 * w - 2); j <= std::min(n - 1, c + 2 * w + 2); j++)
            if (std::labs(j - c) > w && v[j] > empty) nb[m++] = v[j];
        if (m < 2) continue;
        std::nth_element(nb, nb + m / 2, nb + m);
        const float med = nb[m / 2];
        const auto most = limit(med);
        for (long j = std::max(0L, c - w); j <= std::min(n - 1, c + w); j++)
            if (v[j] > most) { v[j] = med; changed++; }
    }
    return changed;
}

} // namespace dect2
