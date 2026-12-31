// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The vector loops of the second sound (atv_sound2.cpp: NICAM and A2, atv_btsc.cpp: BTSC and SAP).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <complex>
#include <cstddef>

namespace dect2 {
namespace sndvec {

constexpr size_t kTurnBlk = 256;                // samples between two exact phasors

// oi + j oq = x[i] * p * r^i, i < n (x == nullptr: oi and oq hold the input): eight phasors that turn by r^8, set anew from double precision every 256 samples. p is moved on by n samples.
DECT2_SIMD_BODY void turnBody(const cf32* x, size_t n, std::complex<double>& p, std::complex<double> r, float* oi, float* oq) {
    double kr[9], ki[9];                        // r^0 .. r^8
    kr[0] = 1; ki[0] = 0;
    const double rr = r.real(), ri = r.imag();
    for (int k = 0; k < 8; k++) { kr[k + 1] = kr[k] * rr - ki[k] * ri; ki[k + 1] = kr[k] * ri + ki[k] * rr; }
    const Vec8f sr = Vec8f{} + (float)kr[8], si = Vec8f{} + (float)ki[8];
    double pr = p.real(), pi = p.imag();
    const float* xf = reinterpret_cast<const float*>(x);
    for (size_t at = 0; at < n; at += kTurnBlk) {
        const size_t m = std::min(kTurnBlk, n - at);
        float *a = oi + at, *b = oq + at, c0[8], s0[8];
        if (xf) { const float* w = xf + 2 * at; for (size_t i = 0; i < m; i++) { a[i] = w[2 * i]; b[i] = w[2 * i + 1]; } }
        for (int k = 0; k < 8; k++) { c0[k] = (float)(pr * kr[k] - pi * ki[k]); s0[k] = (float)(pr * ki[k] + pi * kr[k]); }
        Vec8f c, s, u, v;
        DECT2_VEC_LOAD(c, c0); DECT2_VEC_LOAD(s, s0);
        size_t i = 0;
        for (; i + 8 <= m; i += 8) {
            DECT2_VEC_LOAD(u, a + i); DECT2_VEC_LOAD(v, b + i);
            const Vec8f re = u * c - v * s, im = u * s + v * c, cn = c * sr - s * si;
            s = c * si + s * sr; c = cn;
            DECT2_VEC_STORE(a + i, re); DECT2_VEC_STORE(b + i, im);
        }
        DECT2_VEC_STORE(c0, c); DECT2_VEC_STORE(s0, s);
        for (size_t k = 0; i < m; i++, k++) { const float re = a[i] * c0[k] - b[i] * s0[k]; b[i] = a[i] * s0[k] + b[i] * c0[k]; a[i] = re; }
        // p r^m by squaring, kept at length 1
        double qr = rr, qi = ri;
        for (size_t e = m; e; e >>= 1) {
            if (e & 1) { const double t = pr * qr - pi * qi; pi = pr * qi + pi * qr; pr = t; }
            const double t = qr * qr - qi * qi; qi = 2 * qr * qi; qr = t;
        }
        const double g = 1.5 - 0.5 * (pr * pr + pi * pi);
        pr *= g; pi *= g;
    }
    p = std::complex<double>(pr, pi);
}
DECT2_AVX2_DISPATCH(inline void, turn, (const cf32* x, size_t n, std::complex<double>& p, std::complex<double> r, float* oi, float* oq), (x, n, p, r, oi, oq))

// o[m] = the sum of h[t] x[m D + t] over t < nT, for m < n: for long filters and a large D, 32 products at a time in four sums
DECT2_SIMD_BODY void farFirBody(const float* x, size_t D, const float* h, size_t nT, float* o, size_t n) {
    for (size_t m = 0; m < n; m++) {
        const float* w = x + m * D;
        Vec8f a0 = {}, a1 = {}, a2 = {}, a3 = {}, u, v;
        size_t t = 0;
        for (; t + 32 <= nT; t += 32) {
            DECT2_VEC_LOAD(u, w + t); DECT2_VEC_LOAD(v, h + t); a0 += u * v;
            DECT2_VEC_LOAD(u, w + t + 8); DECT2_VEC_LOAD(v, h + t + 8); a1 += u * v;
            DECT2_VEC_LOAD(u, w + t + 16); DECT2_VEC_LOAD(v, h + t + 16); a2 += u * v;
            DECT2_VEC_LOAD(u, w + t + 24); DECT2_VEC_LOAD(v, h + t + 24); a3 += u * v;
        }
        for (; t + 8 <= nT; t += 8) { DECT2_VEC_LOAD(u, w + t); DECT2_VEC_LOAD(v, h + t); a0 += u * v; }
        a0 = (a0 + a1) + (a2 + a3);
        float s = ((a0[0] + a0[4]) + (a0[1] + a0[5])) + ((a0[2] + a0[6]) + (a0[3] + a0[7]));
        for (; t < nT; t++) s += w[t] * h[t];
        o[m] = s;
    }
}
DECT2_AVX2_DISPATCH(inline void, farFir, (const float* x, size_t D, const float* h, size_t nT, float* o, size_t n), (x, D, h, nT, o, n))

} // namespace sndvec
} // namespace dect2
