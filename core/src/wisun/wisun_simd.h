// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The vector loops of the Wi-SUN receiver (wisun_rx.cpp): the input split and cleaned, the detector's window, one channel taken out of the wide input at its
// own rate, the bit rate's low-pass, the frequency detector.
#pragma once
#include "dect2/dsp/simd.h"
#include "../ble/ble_simd.h"
#include <cmath>
#include <cstddef>

namespace dect2::wisun {

// Interleaved samples into real and imaginary parts; a sample that is not a number, infinite or huge counts as zero
DECT2_SIMD_BODY void splitCleanBody(const float* __restrict x, float* __restrict a, float* __restrict b, int n) {
    for (int j = 0; j < n; j++) {
        const float re = x[2 * j], im = x[2 * j + 1];
        const bool ok = ((int)(std::fabs(re) <= ble::kMaxSample) & (int)(std::fabs(im) <= ble::kMaxSample)) != 0;
        a[j] = ok ? re : 0.f; b[j] = ok ? im : 0.f;
    }
}
DECT2_AVX2_DISPATCH(inline void, splitClean, (const float* __restrict x, float* __restrict a, float* __restrict b, int n), (x, a, b, n))

DECT2_SIMD_BODY void windowBody(const float* __restrict w, const float* __restrict a, const float* __restrict b, float* __restrict oa, float* __restrict ob, int n) {
    for (int j = 0; j < n; j++) { oa[j] = w[j] * a[j]; ob[j] = w[j] * b[j]; }
}
DECT2_AVX2_DISPATCH(inline void, window, (const float* __restrict w, const float* __restrict a, const float* __restrict b, float* __restrict oa, float* __restrict ob, int n), (w, a, b, oa, ob, n))

DECT2_SIMD_BODY void addToBody(float* __restrict s, const float* __restrict p, int n) { for (int j = 0; j < n; j++) s[j] += p[j]; }
DECT2_AVX2_DISPATCH(inline void, addTo, (float* __restrict s, const float* __restrict p, int n), (s, p, n))

// cnt outputs, D inputs apart, of the filter with the complex taps hc - j hs (n of them, padded with zeros to a multiple of 16)
DECT2_SIMD_BODY void takeBody(const float* hc, const float* hs, int n, const float* a, const float* b, int D, float* oa, float* ob, int cnt) {
    for (int k = 0; k < cnt; k++, a += D, b += D) {
        Vec8f p0 = {}, p1 = {}, q0 = {}, q1 = {}, r0 = {}, r1 = {}, s0 = {}, s1 = {}, c0, c1, d0, d1, x0, x1, y0, y1;
        for (int t = 0; t < n; t += 16) {
            DECT2_VEC_LOAD(c0, hc + t); DECT2_VEC_LOAD(c1, hc + t + 8); DECT2_VEC_LOAD(d0, hs + t); DECT2_VEC_LOAD(d1, hs + t + 8);
            DECT2_VEC_LOAD(x0, a + t); DECT2_VEC_LOAD(x1, a + t + 8); DECT2_VEC_LOAD(y0, b + t); DECT2_VEC_LOAD(y1, b + t + 8);
            p0 += c0 * x0; p1 += c1 * x1; q0 += d0 * y0; q1 += d1 * y1;
            r0 += c0 * y0; r1 += c1 * y1; s0 += d0 * x0; s1 += d1 * x1;
        }
        oa[k] = ble::hsum8(p0 + p1 + (q0 + q1)); ob[k] = ble::hsum8(r0 + r1 - (s0 + s1));
    }
}
DECT2_AVX2_DISPATCH(inline void, take, (const float* hc, const float* hs, int n, const float* a, const float* b, int D, float* oa, float* ob, int cnt), (hc, hs, n, a, b, D, oa, ob, cnt))

// Points of a transform out of its eight lanes' (dtr::PowerFft::lanesOnly): point i from the rows at row[i] with the 8 complex factors at c + 16 i
DECT2_SIMD_BODY void pointsBody(const float* re, const float* im, const size_t* row, const float* c, float* oa, float* ob, int cnt) {
    for (int i = 0; i < cnt; i++, c += 16) {
        Vec8f x, y, p, q;
        DECT2_VEC_LOAD(x, re + row[i]); DECT2_VEC_LOAD(y, im + row[i]); DECT2_VEC_LOAD(p, c); DECT2_VEC_LOAD(q, c + 8);
        oa[i] = ble::hsum8(x * p - y * q); ob[i] = ble::hsum8(x * q + y * p);
    }
}
DECT2_AVX2_DISPATCH(inline void, points, (const float* re, const float* im, const size_t* row, const float* c, float* oa, float* ob, int cnt), (re, im, row, c, oa, ob, cnt))

// a + j b times the table tc + j ts and the phase (c, s)
DECT2_SIMD_BODY void turnByBody(float* __restrict a, float* __restrict b, const float* __restrict tc, const float* __restrict ts, float c, float s, int n) {
    for (int j = 0; j < n; j++) {
        const float u = tc[j] * c - ts[j] * s, v = tc[j] * s + ts[j] * c, x = a[j], y = b[j];
        a[j] = x * u - y * v; b[j] = x * v + y * u;
    }
}
DECT2_AVX2_DISPATCH(inline void, turnBy, (float* __restrict a, float* __restrict b, const float* __restrict tc, const float* __restrict ts, float c, float s, int n), (a, b, tc, ts, c, s, n))

// The phase change from the sample before (which is read at a[-1], b[-1]), radians
DECT2_SIMD_BODY void phaseStepBody(const float* __restrict a, const float* __restrict b, float* __restrict f, int n) {
    for (int j = 0; j < n; j++) {
        const float x = a[j] * a[j - 1] + b[j] * b[j - 1], y = b[j] * a[j - 1] - a[j] * b[j - 1];
        const float ax = std::fabs(x), ay = std::fabs(y);
        const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        const float t = mn / (mx > 1e-30f ? mx : 1e-30f), s = t * t;
        float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * t + t;   // as fast_phase.h
        r = ay > ax ? 1.57079632679f - r : r;
        r = x < 0 ? 3.14159265359f - r : r;
        f[j] = y < 0 ? -r : r;
    }
}
DECT2_AVX2_DISPATCH(inline void, phaseStep, (const float* __restrict a, const float* __restrict b, float* __restrict f, int n), (a, b, f, n))

// g[j]: the mean of f[j - L + 1] .. f[j]
DECT2_SIMD_BODY void boxMeanBody(const float* __restrict f, float* __restrict g, int L, int n) {
    for (int j = 0; j < n; j++) g[j] = f[j];
    for (int k = 1; k < L; k++) for (int j = 0; j < n; j++) g[j] += f[j - k];
    const float s = 1.f / (float)L;
    for (int j = 0; j < n; j++) g[j] *= s;
}
DECT2_AVX2_DISPATCH(inline void, boxMean, (const float* __restrict f, float* __restrict g, int L, int n), (f, g, L, n))

} // namespace dect2::wisun
