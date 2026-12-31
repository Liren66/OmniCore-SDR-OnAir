// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FM video: the vector loops of the demodulator (atv_fm.cpp) and of the FPV sound (fpv_live.cpp).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include "atv_sound_kernels.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace fmvec {

typedef int32_t Vec8i __attribute__((vector_size(32)));

// The discriminator: d[i] = the angle of x[i] * conj(x[i-1]) for i < n, eight at a time, good to about 1e-7 rad (the polynomial of Abramowitz &
// Stegun 4.4.49 on [0, 1]). (pr, pi) is the sample before x[0] and becomes the last one. `d` needs room for n rounded up to a multiple of 8. An
// angle that is not a finite number (0 / 0 at a zero sample, NaN or infinity in the input) becomes 0, so nothing of it reaches the filters.
DECT2_SIMD_BODY void discriminateBody(const cf32* x, size_t n, float& pr, float& pi, float* d) {
    constexpr size_t kBlk = 1024;
    float re[kBlk + 8], im[kBlk + 8];   // [0]: the sample before
    const Vec8i absMask = Vec8i{} + 0x7fffffff, expMask = Vec8i{} + 0x7f800000, signMask = Vec8i{} + INT32_MIN;
    const Vec8f zero = {}, halfPi = zero + 1.57079632679f, pi8 = zero + 3.14159265359f;
    for (size_t at = 0; at < n; at += kBlk) {
        const size_t m = std::min(kBlk, n - at);
        const float* xf = reinterpret_cast<const float*>(x + at);
        re[0] = pr; im[0] = pi;
        for (size_t i = 0; i < m; i++) { re[i + 1] = xf[2 * i]; im[i + 1] = xf[2 * i + 1]; }
        pr = re[m]; pi = im[m];
        for (size_t i = m + 1; i < ((m + 7) & ~(size_t)7) + 1; i++) re[i] = im[i] = 0.f;
        for (size_t i = 0; i < m; i += 8) {
            Vec8f ar, ai, br, bi;
            DECT2_VEC_LOAD(ar, re + i); DECT2_VEC_LOAD(ai, im + i);
            DECT2_VEC_LOAD(br, re + i + 1); DECT2_VEC_LOAD(bi, im + i + 1);
            const Vec8f yy = bi * ar - br * ai, xx = br * ar + bi * ai;
            const Vec8f ax = (Vec8f)((Vec8i)xx & absMask), ay = (Vec8f)((Vec8i)yy & absMask);
            const Vec8i steep = (Vec8i)(ay > ax);
            const Vec8f hi = (Vec8f)(((Vec8i)ay & steep) | ((Vec8i)ax & ~steep)), lo = (Vec8f)(((Vec8i)ax & steep) | ((Vec8i)ay & ~steep));
            const Vec8f a = lo / hi, s = a * a;
            Vec8f r = a * (1.f + s * (-0.3333314528f + s * (0.1999355085f + s * (-0.1420889944f + s * (0.1065626393f + s * (-0.0752896400f + s * (0.0429096138f + s * (-0.0161657367f + s * 0.0028662257f))))))));
            r = (Vec8f)(((Vec8i)(halfPi - r) & steep) | ((Vec8i)r & ~steep));
            const Vec8i left = (Vec8i)(xx < zero);
            r = (Vec8f)(((Vec8i)(pi8 - r) & left) | ((Vec8i)r & ~left));
            r = (Vec8f)((Vec8i)r ^ ((Vec8i)(yy < zero) & signMask));
            const Vec8i bad = (Vec8i)(((Vec8i)r & expMask) == expMask);
            r = (Vec8f)((Vec8i)r & ~bad);
            DECT2_VEC_STORE(d + at + i, r);
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, discriminate, (const cf32* x, size_t n, float& pr, float& pi, float* d), (x, n, pr, pi, d))

constexpr int kMaxDecim = 16, kMaxTaps = 256;   // the longest low-pass; a decimation above kMaxDecim takes the plain loop
constexpr int kFirBlk = 512;                    // outputs a round

// One round of addFir: K vectors of outputs, the taps in the inner loop, so that no sum waits for the one before
template <class V, int K>
DECT2_SIMD_BODY void addFirRound(const float* p, const float* c, int nc, float* o) {
    constexpr int L = (int)(sizeof(V) / sizeof(float));
    V a[K];
    for (int i = 0; i < K; i++) std::memcpy(&a[i], o + i * L, sizeof(V));
    for (int j = 0; j < nc; j++) {
        const V k = V{} + c[j];
        for (int i = 0; i < K; i++) { V v; std::memcpy(&v, p + j + i * L, sizeof(V)); a[i] += v * k; }
    }
    for (int i = 0; i < K; i++) std::memcpy(o + i * L, &a[i], sizeof(V));
}

// n sums of c[j] p[m + j] over j < nc, added to o[m]. The vectors are as wide as the registers: GCC keeps wider ones in memory, which took
// three times as long on ARM.
DECT2_SIMD_BODY void addFir(const float* p, const float* c, int nc, float* o, int n) {
    int m = 0;
#if defined(__x86_64__)
    for (; m + 32 <= n; m += 32) addFirRound<Vec8f, 4>(p + m, c, nc, o + m);
    for (; m + 8 <= n; m += 8) addFirRound<Vec8f, 1>(p + m, c, nc, o + m);
#else
    typedef float Vec4 __attribute__((vector_size(16)));
#if defined(__clang__)
    constexpr int kSums = 8;
#else
    constexpr int kSums = 4;        // GCC moves the taps between registers and memory with more
#endif
    for (; m + 4 * kSums <= n; m += 4 * kSums) addFirRound<Vec4, kSums>(p + m, c, nc, o + m);
    for (; m + 4 <= n; m += 4) addFirRound<Vec4, 1>(p + m, c, nc, o + m);
#endif
    for (; m < n; m++) { float a = o[m]; for (int j = 0; j < nc; j++) a += p[m + j] * c[j]; o[m] = a; }
}

// The decimating low-pass: o[m] = the sum of h[t] x[m D + t] over t < nT, for m < n. x is sorted into its D phases first; in a phase the windows of
// neighbouring outputs are one value apart, which addFir needs.
DECT2_SIMD_BODY void decimFirBody(const float* x, const float* h, int nT, int D, float* o, size_t n) {
    if (D > kMaxDecim || nT > kMaxTaps) {
        for (size_t m = 0; m < n; m++) { float a = 0; for (int t = 0; t < nT; t++) a += x[m * (size_t)D + (size_t)t] * h[t]; o[m] = a; }
        return;
    }
    float ph[kFirBlk + kMaxTaps], c[kMaxTaps];
    for (size_t at = 0; at < n; at += (size_t)kFirBlk) {
        const int b = (int)std::min((size_t)kFirBlk, n - at);
        const float* w = x + at * (size_t)D;
        for (int m = 0; m < b; m++) o[at + (size_t)m] = 0.f;
        for (int p = 0; p < D && p < nT; p++) {
            const int nc = (nT - p + D - 1) / D;
            for (int j = 0; j < nc; j++) c[j] = h[j * D + p];
            const float* src = w;
            if (D > 1) { for (int j = 0; j < b + nc - 1; j++) ph[j] = w[j * D + p]; src = ph; }
            addFir(src, c, nc, o + at, b);
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, decimFir, (const float* x, const float* h, int nT, int D, float* o, size_t n), (x, h, nT, D, o, n))

// The same sums, by the way that is the quickest for the filter at hand: whole blocks of outputs for a small decimation, sums of 32 products else.
inline void fir(const float* x, int D, const float* h, float* o, int n, int nT) {
#if defined(__APPLE__) && !defined(DECT2_PORTABLE)
    desamp(x, D, h, o, n, nT);
#else
    if (D <= 4 && nT <= kMaxTaps) decimFir(x, h, nT, D, o, (size_t)n);
    else sndvec::farFir(x, (size_t)D, h, (size_t)nT, o, (size_t)n);
#endif
}

constexpr int kHilbertTaps = 8;                 // the odd lags 1, 3 .. 15

// q[m] = the sum of h[j] (c[m - 2 j - 1] - c[m + 2 j + 1]) for m < n
DECT2_SIMD_BODY void hilbertBody(const float* c, const float* h, float* q, size_t n) {
    size_t m = 0;
    for (; m + 16 <= n; m += 16) {
        Vec8f a0 = {}, a1 = {}, l0, l1, r0, r1;
        for (int j = 0; j < kHilbertTaps; j++) {
            const float *l = c + m - (2 * j + 1), *r = c + m + (2 * j + 1);
            DECT2_VEC_LOAD(l0, l); DECT2_VEC_LOAD(l1, l + 8); DECT2_VEC_LOAD(r0, r); DECT2_VEC_LOAD(r1, r + 8);
            a0 += (l0 - r0) * h[j]; a1 += (l1 - r1) * h[j];
        }
        DECT2_VEC_STORE(q + m, a0); DECT2_VEC_STORE(q + m + 8, a1);
    }
    for (; m < n; m++) { float a = 0; for (int j = 0; j < kHilbertTaps; j++) a += h[j] * (c[(std::ptrdiff_t)m - (2 * j + 1)] - c[m + (size_t)(2 * j + 1)]); q[m] = a; }
}
DECT2_AVX2_DISPATCH(inline void, hilbert, (const float* c, const float* h, float* q, size_t n), (c, h, q, n))

} // namespace fmvec
} // namespace dect2
