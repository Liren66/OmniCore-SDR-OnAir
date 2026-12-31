// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analogue TV NTSC line comb: the delayed line must be the sinusoid one line period later, and on a vertically still colour bar the comb must
// take out exactly the chrominance (leaving the luminance, cross-colour cancelled), while a diagonal edge must not give NaN or leave the comb's range.
#include "dect2/atv/atv_comb.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

using namespace dect2;

int main() {
    int bad = 0;
    const double kP = 3.14159265358979323846;
    const double f = 0.358;                                   // chroma subcarrier: 3.58 MHz at 10 Msamples/s, in cycles per sample

    // 1. the delayed line: a sinusoid in a ring, read at a fractional position one line period back
    {
        const uint64_t mask = 4095;
        std::vector<float> ring(mask + 1);
        for (uint64_t n = 0; n <= mask; n++) ring[n] = (float)std::sin(2 * kP * f * (double)n);
        const double pos0 = 1000.37;
        std::vector<float> out(200);
        combPrevLine(ring.data(), mask, pos0, out.size(), out.data());
        double worst = 0;
        for (size_t k = 0; k < out.size(); k++) worst = std::fmax(worst, std::fabs(out[k] - std::sin(2 * kP * f * (pos0 + (double)k))));
        if (!(worst < 0.02)) { std::printf("FAIL delayed line error %g\n", worst); bad++; }
    }

    // 2. a vertically still colour bar: the line above has the chrominance inverted (NTSC), the edges of the bars are the same on both lines.
    //    The comb must return the chrominance exactly, so the luminance (cur - out) is the bar's luminance with no cross-colour.
    const size_t n = 400;
    std::vector<float> cur(n), prev(n), bp(n), out(n), trueC(n), trueY(n);
    for (size_t k = 0; k < n; k++) {
        const double y = (k >= 100 && k < 300) ? 0.5 : 0.3;
        const double c = 0.2 * std::sin(2 * kP * f * (double)k);
        trueY[k] = (float)y; trueC[k] = (float)c;
        cur[k] = (float)(y + c);
        prev[k] = (float)(y - c);
        bp[k] = (float)c;                                    // an ideal notch: exactly the chrominance
    }
    ntscCombChroma(cur.data(), prev.data(), bp.data(), out.data(), n);
    double worstC = 0, worstY = 0;
    for (size_t k = 0; k < n; k++) {
        worstC = std::fmax(worstC, std::fabs(out[k] - trueC[k]));
        worstY = std::fmax(worstY, std::fabs((cur[k] - out[k]) - trueY[k]));
    }
    if (!(worstC < 1e-3) || !(worstY < 1e-3)) { std::printf("FAIL still bar: chroma error %g, luma error %g\n", worstC, worstY); bad++; }

    // 3. a diagonal edge: the line above has the edge three samples later. Away from the edge the comb still holds; at the edge it may fall back
    //    to the band-pass, so the result must stay finite and between the comb value and the band-pass value.
    std::vector<float> prevD(n);
    for (size_t k = 0; k < n; k++) {
        const double y = (k >= 103 && k < 303) ? 0.5 : 0.3;      // edge moved by three samples
        const double c = 0.2 * std::sin(2 * kP * f * (double)k);
        prevD[k] = (float)(y - c);
    }
    ntscCombChroma(cur.data(), prevD.data(), bp.data(), out.data(), n);
    double worstFar = 0;
    for (size_t k = 0; k < n; k++) {
        if (!std::isfinite(out[k])) { std::printf("FAIL diagonal edge: non-finite at %zu\n", k); bad++; break; }
        const bool far = (k + 12 < 100) || (k > 112 && k + 12 < 300) || (k > 315);
        if (far) worstFar = std::fmax(worstFar, std::fabs(out[k] - trueC[k]));
    }
    if (!(worstFar < 1e-3)) { std::printf("FAIL diagonal edge: comb off away from the edge, error %g\n", worstFar); bad++; }

    // 4. any length, any place in the ring (its end included) and any width of the window: what the formulas give, sample by sample
    {
        const uint64_t mask = 1023;
        std::vector<float> ring(mask + 1);
        uint32_t r = 1;
        for (float& v : ring) { r = r * 1664525u + 1013904223u; v = (float)(r >> 8) / 16777216.f - 0.5f; }
        double worstD = 0, worstM = 0;
        for (int t = 0; t < 300; t++) {
            const size_t len = 1 + (size_t)(t * 37 % 900);
            const int half = t % 7;
            const int64_t at = 1000 + t * 91;
            std::vector<float> d(len + 1, 77.f), a(len), b(len), o(len + 1, 77.f);
            combPrevLine(ring.data(), mask, (double)at, len, d.data());                  // on a sample: that sample
            for (size_t k = 0; k < len; k++) worstD = std::fmax(worstD, std::fabs(d[k] - ring[(uint64_t)(at + (int64_t)k) & mask]));
            for (size_t k = 0; k < len; k++) { a[k] = ring[(k * 3 + (size_t)t) & mask]; b[k] = 0.5f * (a[k] - d[k]) + 0.4f * ring[(k + 5) & mask] * (float)(k / 64 % 3); }
            ntscCombChroma(a.data(), d.data(), b.data(), o.data(), len, half);
            for (size_t k = 0; k < len; k++) {
                double ed = 0, ec = 0, eb = 0;
                for (int64_t j = std::max<int64_t>(0, (int64_t)k - half); j <= std::min<int64_t>((int64_t)len - 1, (int64_t)k + half); j++) {
                    const double c = 0.5 * ((double)a[(size_t)j] - d[(size_t)j]), p = b[(size_t)j];
                    ed += (c - p) * (c - p); ec += c * c; eb += p * p;
                }
                const double s = std::fmin(1.0, std::fmax(0.0, (0.5 - ed / (ec + eb + 1e-6)) / 0.25));
                worstM = std::fmax(worstM, std::fabs(o[k] - (s * 0.5 * ((double)a[k] - d[k]) + (1 - s) * b[k])));
            }
            if (d[len] != 77.f || o[len] != 77.f) { std::printf("FAIL length %zu: written past the end\n", len); bad++; }
        }
        if (!(worstD < 1e-6) || !(worstM < 5e-6)) { std::printf("FAIL against the formulas: delayed line %g, mix %g\n", worstD, worstM); bad++; }
    }

    std::printf(bad ? "FAIL: %d checks failed\n" : "ok: NTSC line comb: delayed line, still bar and diagonal edge\n", bad);
    return bad ? 1 : 0;
}
