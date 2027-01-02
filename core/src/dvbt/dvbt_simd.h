// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The loops of the DVB-T receiver's channel estimate, each compiled for the baseline and for AVX2 (dect2/dsp/simd.h). Real and imaginary parts
// in rows of their own: a filter runs over a row of outputs, tap by tap, so nothing is summed across the lanes. Checked against plain code in tests/dvbt/test_dvbt_simd.cpp.
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstring>
#include <vector>

namespace dect2::dvbt {

// The loops below are written for vectors of any width: four floats in the baseline (one register everywhere: eight of them in two registers cost
// a compiler without AVX2 far more than twice as much), eight in the AVX2 copy.
typedef float Vec4 __attribute__((vector_size(16)));
template <class V> DECT2_SIMD_BODY void loadV(V& v, const float* p) { std::memcpy(&v, p, sizeof(V)); }
template <class V> DECT2_SIMD_BODY void storeV(float* p, const V& v) { std::memcpy(p, &v, sizeof(V)); }
#ifdef DECT2_X86_DISPATCH
#define DVBT_KERNEL(name, params, args) \
    DECT2_AVX2_TARGET static void name##Avx2 params { name##Body<Vec8f> args; } \
    inline void name params { if (::dect2::cpuHasAvx2()) name##Avx2 args; else name##Body<Vec4> args; }
#else
#define DVBT_KERNEL(name, params, args) inline void name params { name##Body<Vec4> args; }
#endif
#if defined(__aarch64__)
inline constexpr bool kWideSum = true;    // 32 registers and four multipliers: sixteen sums at a time keep them busy
#else
inline constexpr bool kWideSum = false;   // 16 registers
#endif

// The sums of one vector of outputs, the four products of a complex one apart: each sum waits for one addition per term, not for two
template <class V> struct ProductSums { V ac{}, bd{}, ad{}, bc{}; };
template <class V> DECT2_SIMD_BODY void addTerm(ProductSums<V>& s, const float* xr, const float* xi, float u, float v) {
    V a, b; loadV(a, xr); loadV(b, xi);
    s.ac += a * u; s.bd += b * v; s.ad += a * v; s.bc += b * u;
}
template <class V> DECT2_SIMD_BODY void storeSums(const ProductSums<V>& s, float* yr, float* yi) { storeV<V>(yr, s.ac - s.bd); storeV<V>(yi, s.ad + s.bc); }
// (yr, yi)[m] = sum over i < terms of w[i] (re(i), im(i))[m], for m < n; w: real and imaginary part side by side
template <class V, class Re, class Im> DECT2_SIMD_BODY void sumTerms(Re re, Im im, const float* __restrict w, int terms, float* __restrict yr, float* __restrict yi, int n) {
    constexpr int L = (int)(sizeof(V) / sizeof(float));
    int m = 0;
    if constexpr (kWideSum) for (; m + 4 * L <= n; m += 4 * L) {
        ProductSums<V> a, b, c, d;
        for (int i = 0; i < terms; i++) {
            const float* const x = re(i) + m; const float* const y = im(i) + m; const float u = w[2 * i], v = w[2 * i + 1];
            addTerm(a, x, y, u, v); addTerm(b, x + L, y + L, u, v); addTerm(c, x + 2 * L, y + 2 * L, u, v); addTerm(d, x + 3 * L, y + 3 * L, u, v);
        }
        storeSums(a, yr + m, yi + m); storeSums(b, yr + m + L, yi + m + L); storeSums(c, yr + m + 2 * L, yi + m + 2 * L); storeSums(d, yr + m + 3 * L, yi + m + 3 * L);
    }
    for (; m + 2 * L <= n; m += 2 * L) {
        ProductSums<V> a, b;
        for (int i = 0; i < terms; i++) {
            const float* const x = re(i) + m; const float* const y = im(i) + m; const float u = w[2 * i], v = w[2 * i + 1];
            addTerm(a, x, y, u, v); addTerm(b, x + L, y + L, u, v);
        }
        storeSums(a, yr + m, yi + m); storeSums(b, yr + m + L, yi + m + L);
    }
    for (; m < n; m++) {
        float ac = 0, bd = 0, ad = 0, bc = 0;
        for (int i = 0; i < terms; i++) { const float a = re(i)[m], b = im(i)[m], u = w[2 * i], v = w[2 * i + 1]; ac += a * u; bd += b * v; ad += a * v; bc += b * u; }
        yr[m] = ac - bd; yi[m] = ad + bc;
    }
}

// (yr, yi)[m] = sum over i < taps of w[i] (xr, xi)[m + i], for m < n; w: real and imaginary part side by side
template <class V> DECT2_SIMD_BODY void firRowBody(const float* __restrict xr, const float* __restrict xi, const float* __restrict w, int taps, float* __restrict yr, float* __restrict yi, int n) {
    sumTerms<V>([&](int i) { return xr + i; }, [&](int i) { return xi + i; }, w, taps, yr, yi, n);
}
DVBT_KERNEL(firRow, (const float* __restrict xr, const float* __restrict xi, const float* __restrict w, int taps, float* __restrict yr, float* __restrict yi, int n), (xr, xi, w, taps, yr, yi, n))

// (yr, yi)[m] = sum over i < rows of w[i] (xr[i], xi[i])[m], for m < n
template <class V> DECT2_SIMD_BODY void rowSumBody(const float* const* xr, const float* const* xi, const float* __restrict w, int rows, float* __restrict yr, float* __restrict yi, int n) {
    sumTerms<V>([&](int i) { return xr[i]; }, [&](int i) { return xi[i]; }, w, rows, yr, yi, n);
}
DVBT_KERNEL(rowSum, (const float* const* xr, const float* const* xi, const float* __restrict w, int rows, float* __restrict yr, float* __restrict yi, int n), (xr, xi, w, rows, yr, yi, n))

// n values of each of three rows, one after the other in turn
inline void weave3(const float* a, const float* b, const float* c, float* out, int n) {
    int m = 0;
    for (; m + 4 <= n; m += 4) {
        Vec4 x, y, z; loadV(x, a + m); loadV(y, b + m); loadV(z, c + m);
        const Vec4 xy = __builtin_shufflevector(x, y, 0, 4, 1, 5), yz = __builtin_shufflevector(y, z, 1, 5, 2, 6), zx = __builtin_shufflevector(z, x, 2, 7, 3, 3), hi = __builtin_shufflevector(y, z, 3, 7, 3, 7);
        const Vec4 z0 = __builtin_shufflevector(z, x, 0, 5, 0, 5), x2 = __builtin_shufflevector(x, y, 2, 6, 2, 6);
        storeV<Vec4>(out + 3 * m, __builtin_shufflevector(xy, z0, 0, 1, 4, 5));
        storeV<Vec4>(out + 3 * m + 4, __builtin_shufflevector(yz, x2, 0, 1, 4, 5));
        storeV<Vec4>(out + 3 * m + 8, __builtin_shufflevector(zx, hi, 0, 1, 4, 5));
    }
    for (; m < n; m++) { out[3 * m] = a[m]; out[3 * m + 1] = b[m]; out[3 * m + 2] = c[m]; }
}
// the same with four rows
inline void weave4(const float* const* r, float* out, int n) {
    int m = 0;
    for (; m + 4 <= n; m += 4) {
        Vec4 a, b, c, d; loadV(a, r[0] + m); loadV(b, r[1] + m); loadV(c, r[2] + m); loadV(d, r[3] + m);
        const Vec4 ab0 = __builtin_shufflevector(a, b, 0, 4, 1, 5), ab1 = __builtin_shufflevector(a, b, 2, 6, 3, 7), cd0 = __builtin_shufflevector(c, d, 0, 4, 1, 5), cd1 = __builtin_shufflevector(c, d, 2, 6, 3, 7);
        storeV<Vec4>(out + 4 * m, __builtin_shufflevector(ab0, cd0, 0, 1, 4, 5)); storeV<Vec4>(out + 4 * m + 4, __builtin_shufflevector(ab0, cd0, 2, 3, 6, 7));
        storeV<Vec4>(out + 4 * m + 8, __builtin_shufflevector(ab1, cd1, 0, 1, 4, 5)); storeV<Vec4>(out + 4 * m + 12, __builtin_shufflevector(ab1, cd1, 2, 3, 6, 7));
    }
    for (; m < n; m++) for (int q = 0; q < 4; q++) out[4 * m + q] = r[q][m];
}

// a, b: real and imaginary part side by side -> apart, and back
template <class V> DECT2_SIMD_BODY void split(const V& a, const V& b, V& re, V& im) {
    if constexpr (sizeof(V) == 16) { re = __builtin_shufflevector(a, b, 0, 2, 4, 6); im = __builtin_shufflevector(a, b, 1, 3, 5, 7); }
    else { re = __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14); im = __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15); }
}
template <class V> DECT2_SIMD_BODY void join(const V& re, const V& im, V& a, V& b) {
    if constexpr (sizeof(V) == 16) { a = __builtin_shufflevector(re, im, 0, 4, 1, 5); b = __builtin_shufflevector(re, im, 2, 6, 3, 7); }
    else { a = __builtin_shufflevector(re, im, 0, 8, 1, 9, 2, 10, 3, 11); b = __builtin_shufflevector(re, im, 4, 12, 5, 13, 6, 14, 7, 15); }
}
// out[k] = in[k] c t[k] for k < n; in, out: real and imaginary part side by side, t in two rows
template <class V> DECT2_SIMD_BODY void turnRowBody(const float* __restrict in, float cr, float ci, const float* __restrict tr, const float* __restrict ti, float* __restrict out, int n) {
    constexpr int L = (int)(sizeof(V) / sizeof(float));
    int k = 0;
    for (; k + L <= n; k += L) {
        V a, b, x, y, u, v; loadV(a, in + 2 * k); loadV(b, in + 2 * k + L); split(a, b, x, y); loadV(u, tr + k); loadV(v, ti + k);
        const V r = u * cr - v * ci, i = u * ci + v * cr, p = x * r - y * i, q = x * i + y * r;
        join(p, q, a, b); storeV<V>(out + 2 * k, a); storeV<V>(out + 2 * k + L, b);
    }
    for (; k < n; k++) {
        const float r = tr[k] * cr - ti[k] * ci, i = tr[k] * ci + ti[k] * cr, x = in[2 * k], y = in[2 * k + 1];
        out[2 * k] = x * r - y * i; out[2 * k + 1] = x * i + y * r;
    }
}
DVBT_KERNEL(turnRow, (const float* __restrict in, float cr, float ci, const float* __restrict tr, const float* __restrict ti, float* __restrict out, int n), (in, cr, ci, tr, ti, out, n))

// the same with the real and the imaginary parts of the result apart
template <class V> DECT2_SIMD_BODY void turnApartBody(const float* __restrict in, float cr, float ci, const float* __restrict tr, const float* __restrict ti, float* __restrict re, float* __restrict im, int n) {
    constexpr int L = (int)(sizeof(V) / sizeof(float));
    int k = 0;
    for (; k + L <= n; k += L) {
        V a, b, x, y, u, v; loadV(a, in + 2 * k); loadV(b, in + 2 * k + L); split(a, b, x, y); loadV(u, tr + k); loadV(v, ti + k);
        const V r = u * cr - v * ci, i = u * ci + v * cr;
        storeV<V>(re + k, x * r - y * i); storeV<V>(im + k, x * i + y * r);
    }
    for (; k < n; k++) {
        const float r = tr[k] * cr - ti[k] * ci, i = tr[k] * ci + ti[k] * cr, x = in[2 * k], y = in[2 * k + 1];
        re[k] = x * r - y * i; im[k] = x * i + y * r;
    }
}
DVBT_KERNEL(turnApart, (const float* __restrict in, float cr, float ci, const float* __restrict tr, const float* __restrict ti, float* __restrict re, float* __restrict im, int n), (in, cr, ci, tr, ti, re, im, n))

// e[q]: the energy of the eight complex samples from x + 16 q; returns the largest
inline float energies8(const float* __restrict x, float* __restrict e, int n) {
    float top = 0;
    for (int q = 0; q < n; q++, x += 16) {
        float t[4];
        for (int l = 0; l < 4; l++) t[l] = (x[l] * x[l] + x[4 + l] * x[4 + l]) + (x[8 + l] * x[8 + l] + x[12 + l] * x[12 + l]);
        e[q] = (t[0] + t[1]) + (t[2] + t[3]);
        top = std::max(top, e[q]);
    }
    return top;
}

// out[0] + j out[1] = sum over i < n of x[i] conj(y[i]); x, y: n real parts, then n imaginary parts
DECT2_SIMD_BODY void rowCorrBody(const float* x, const float* y, int n, float* out) {
    Vec8f r{}, q{};
    int i = 0;
    for (; i + 8 <= n; i += 8) {
        Vec8f a, b, c, d;
        DECT2_VEC_LOAD(a, x + i); DECT2_VEC_LOAD(b, x + n + i); DECT2_VEC_LOAD(c, y + i); DECT2_VEC_LOAD(d, y + n + i);
        r += a * c; q += b * c; r += b * d; q -= a * d;
    }
    float sr = 0, sq = 0;
    for (; i < n; i++) { sr += x[i] * y[i] + x[n + i] * y[n + i]; sq += x[n + i] * y[i] - x[i] * y[n + i]; }
    for (int l = 0; l < 8; l++) { sr += r[l]; sq += q[l]; }
    out[0] = sr; out[1] = sq;
}
DECT2_AVX2_DISPATCH(inline void, rowCorr, (const float* x, const float* y, int n, float* out), (x, y, n, out))

// sum over i < n of a[i] b[i]
DECT2_SIMD_BODY double dotRowBody(const double* a, const double* b, int n) {
    double s[16] = {};
    int i = 0;
    for (; i + 16 <= n; i += 16) for (int l = 0; l < 16; l++) s[l] += a[i + l] * b[i + l];
    double t = 0;
    for (; i < n; i++) t += a[i] * b[i];
    for (int l = 0; l < 16; l++) t += s[l];
    return t;
}
DECT2_AVX2_DISPATCH(inline double, dotRow, (const double* a, const double* b, int n), (a, b, n))

// One symbol's cells, all K carriers: cell and noise variance per real dimension from the channel h (with its error variance he), and the slow
// averages of received (pp) against expected (pq) power per carrier, of the carriers with data = 1 only: one that carries more than it should has
// an interferer on it, and its noise is raised by what is too much
struct CellRows { const float* y; const float* h; const float* he; const float* data; float* pp; float* pq; float* cnt; float* eq; float* n0; };
DECT2_SIMD_BODY void equaliseRowBody(const CellRows& c, float s2, bool watch, int n) {
    const float* __restrict y = c.y; const float* __restrict h = c.h; const float* __restrict he = c.he; const float* __restrict data = c.data;
    float* __restrict pp = c.pp; float* __restrict pq = c.pq; float* __restrict cnt = c.cnt; float* __restrict eq = c.eq; float* __restrict n0 = c.n0;
    const float s2h = 0.5f * s2;
    if (!watch) {
        for (int k = 0; k < n; k++) {
            const float yr = y[2 * k], yi = y[2 * k + 1], hr = h[2 * k], hi = h[2 * k + 1], h2 = hr * hr + hi * hi, r = 1.f / (h2 > 1e-9f ? h2 : 1e-9f);
            eq[2 * k] = (yr * hr + yi * hi) * r; eq[2 * k + 1] = (yi * hr - yr * hi) * r;
            n0[k] = (s2h + 0.5f * he[k]) * r;
        }
        return;
    }
    for (int k = 0; k < n; k++) {
        const float yr = y[2 * k], yi = y[2 * k + 1], hr = h[2 * k], hi = h[2 * k + 1], h2 = hr * hr + hi * hi, r = 1.f / (h2 > 1e-9f ? h2 : 1e-9f);
        eq[2 * k] = (yr * hr + yi * hi) * r; eq[2 * k + 1] = (yi * hr - yr * hi) * r;
        const float q = h2 + s2 + he[k], y2 = yr * yr + yi * yi, top = 40.f * q, p = y2 < top ? y2 : top;
        const float cn = cnt[k] + data[k], a1 = 1.f / (cn > 1.f ? cn : 1.f), a = (a1 > 1.f / 32 ? a1 : 1.f / 32) * data[k];
        const float ap = pp[k] + a * (p - pp[k]), aq = pq[k] + a * (q - pq[k]);
        pp[k] = ap; pq[k] = aq; cnt[k] = cn < 60000.f ? cn : 60000.f;
        const float more = cn >= 24.f ? ap - 1.6f * aq : 0.f, add = 0.5f * (ap - aq) * r;
        n0[k] = (s2h + 0.5f * he[k]) * r + (more > 0.f ? add : 0.f);
    }
}
DECT2_AVX2_DISPATCH(inline void, equaliseRow, (const CellRows& c, float s2, bool watch, int n), (c, s2, watch, n))

// equaliseRow with watch, once every carrier has been a data carrier for 32 symbols: the averages have their full length, nothing is counted, and
// one division per carrier is left. The channel in two rows.
struct SettledRows { const float* y; const float* hr; const float* hi; const float* he; const float* data; float* pp; float* pq; float* eq; float* n0; };
template <class V> DECT2_SIMD_BODY void settledStep(const V& yr, const V& yi, const V& hr, const V& hi, const V& he, const V& data, V& pp, V& pq, V& er, V& ei, V& n0, float s2) {
    const V zero{}, least = zero + 1e-9f;
    const V h2 = hr * hr + hi * hi, r = 1.f / (h2 > least ? h2 : least);
    er = (yr * hr + yi * hi) * r; ei = (yi * hr - yr * hi) * r;
    const V q = h2 + s2 + he, y2 = yr * yr + yi * yi, top = 40.f * q, p = y2 < top ? y2 : top, a = data * (1.f / 32);
    pp += a * (p - pp); pq += a * (q - pq);
    const V more = pp - 1.6f * pq, add = 0.5f * (pp - pq);
    n0 = (0.5f * s2 + 0.5f * he + (more > zero ? add : zero)) * r;
}
template <class V> DECT2_SIMD_BODY void equaliseSettledBody(const SettledRows& c, float s2, int n) {
    constexpr int L = (int)(sizeof(V) / sizeof(float));
    const float* __restrict y = c.y; float* __restrict pp = c.pp; float* __restrict pq = c.pq; float* __restrict eq = c.eq; float* __restrict n0 = c.n0;
    int k = 0;
    for (; k + L <= n; k += L) {
        V a, b, yr, yi, hr, hi, he, data, p, q, er, ei, nz;
        loadV(a, y + 2 * k); loadV(b, y + 2 * k + L); split(a, b, yr, yi);
        loadV(hr, c.hr + k); loadV(hi, c.hi + k); loadV(he, c.he + k); loadV(data, c.data + k); loadV(p, pp + k); loadV(q, pq + k);
        settledStep(yr, yi, hr, hi, he, data, p, q, er, ei, nz, s2);
        storeV(pp + k, p); storeV(pq + k, q); storeV(n0 + k, nz);
        join(er, ei, a, b); storeV(eq + 2 * k, a); storeV(eq + 2 * k + L, b);
    }
    for (; k < n; k++) {   // the last ones: the same in the first lane
        V yr{}, yi{}, hr{}, hi{}, he{}, data{}, p{}, q{}, er, ei, nz;
        yr[0] = y[2 * k]; yi[0] = y[2 * k + 1]; hr[0] = c.hr[k]; hi[0] = c.hi[k]; he[0] = c.he[k]; data[0] = c.data[k]; p[0] = pp[k]; q[0] = pq[k];
        settledStep(yr, yi, hr, hi, he, data, p, q, er, ei, nz, s2);
        pp[k] = p[0]; pq[k] = q[0]; n0[k] = nz[0]; eq[2 * k] = er[0]; eq[2 * k + 1] = ei[0];
    }
}
DVBT_KERNEL(equaliseSettled, (const SettledRows& c, float s2, int n), (c, s2, n))

// The interpolation filters between the pilots: position p (0 .. 3 T - 3 carriers after the first of T pilots, 3 carriers apart) from the T
// pilots, x = A^-1 b with A[i][j] = r(3 (i - j)) + ridge (i = j) and b[i] = r(3 i - p); r(-m) = conj r(m). Out: conj x in w (T per position, real
// and imaginary part side by side) and the error variance r(0) - b^H A^-1 b. A is Toeplitz and Hermitian, so the filter of the mirrored position
// is the conjugate read backwards: only the first half is solved, all its positions side by side.
template <int T> struct PilotFilters {
    static constexpr int kPos = 3 * T - 2, kHalf = kPos / 2, kLanes = (kHalf + 7) / 8 * 8;
    using cd = std::complex<double>;
    // L: the lower triangle, column by column divided; the diagonal real
    DECT2_SIMD_BODY void solveBody(const double* lr, const double* li, double* __restrict xr, double* __restrict xi, double* __restrict e) {
        for (int i = 0; i < T; i++) {
            double* __restrict r = xr + i * kLanes; double* __restrict q = xi + i * kLanes;
            for (int k = 0; k < i; k++) {
                const double a = lr[i * T + k], b = li[i * T + k]; const double* __restrict u = xr + k * kLanes; const double* __restrict v = xi + k * kLanes;
                for (int l = 0; l < kLanes; l++) { r[l] -= a * u[l]; r[l] += b * v[l]; q[l] -= a * v[l]; q[l] -= b * u[l]; }
            }
            const double d = 1.0 / lr[i * T + i];
            for (int l = 0; l < kLanes; l++) { r[l] *= d; q[l] *= d; e[l] -= r[l] * r[l] + q[l] * q[l]; }
        }
        for (int i = T - 1; i >= 0; i--) {
            double* __restrict r = xr + i * kLanes; double* __restrict q = xi + i * kLanes;
            for (int k = i + 1; k < T; k++) {
                const double a = lr[k * T + i], b = li[k * T + i]; const double* __restrict u = xr + k * kLanes; const double* __restrict v = xi + k * kLanes;   // times conj L[k][i]
                for (int l = 0; l < kLanes; l++) { r[l] -= a * u[l]; r[l] -= b * v[l]; q[l] -= a * v[l]; q[l] += b * u[l]; }
            }
            const double d = 1.0 / lr[i * T + i];
            for (int l = 0; l < kLanes; l++) { r[l] *= d; q[l] *= d; }
        }
    }
    DECT2_AVX2_TARGET static void solveAvx2(const double* lr, const double* li, double* xr, double* xi, double* e) { solveBody(lr, li, xr, xi, e); }
    std::vector<double> lr = std::vector<double>((size_t)(T * T)), li = lr, xr = std::vector<double>((size_t)(T * kLanes)), xi = xr;
    void build(const cd* r, double ridge, std::vector<std::complex<float>>& w, std::vector<float>& err) {
        auto R = [&](int m) { return m >= 0 ? r[m] : std::conj(r[-m]); };
        for (int j = 0; j < T; j++) {
            double d = r[0].real() + ridge;
            for (int k = 0; k < j; k++) d -= lr[j * T + k] * lr[j * T + k] + li[j * T + k] * li[j * T + k];
            d = std::sqrt(std::max(d, 1e-12)); lr[j * T + j] = d; li[j * T + j] = 0;
            for (int i = j + 1; i < T; i++) {
                cd s = R(3 * (i - j));
                for (int k = 0; k < j; k++) s -= cd(lr[i * T + k], li[i * T + k]) * cd(lr[j * T + k], -li[j * T + k]);
                lr[i * T + j] = s.real() / d; li[i * T + j] = s.imag() / d;
            }
        }
        double e[kLanes];
        for (int l = 0; l < kLanes; l++) e[l] = r[0].real();
        for (int i = 0; i < T; i++) for (int l = 0; l < kLanes; l++) { const cd b = R(3 * i - std::min(l, kPos - 1)); xr[i * kLanes + l] = b.real(); xi[i * kLanes + l] = b.imag(); }
#ifdef DECT2_X86_DISPATCH
        if (cpuHasAvx2()) solveAvx2(lr.data(), li.data(), xr.data(), xi.data(), e); else
#endif
        solveBody(lr.data(), li.data(), xr.data(), xi.data(), e);
        w.resize((size_t)(kPos * T)); err.resize((size_t)kPos);
        for (int p = 0; p < kHalf; p++) {
            for (int i = 0; i < T; i++) {
                const float a = (float)xr[i * kLanes + p], b = (float)xi[i * kLanes + p];
                w[p * T + i] = {a, -b}; w[(kPos - 1 - p) * T + (T - 1 - i)] = {a, b};
            }
            err[p] = err[kPos - 1 - p] = (float)std::max(0.0, e[p]);
        }
    }
};

} // namespace dect2::dvbt
