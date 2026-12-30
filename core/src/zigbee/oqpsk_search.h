// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The 802.15.4 O-QPSK preamble search in blocks (zigbee_rx.cpp): the chip decisions as one bit per sample, and the count of wrong chips against the
// preamble symbol for 64 samples at a time with logic operations on whole words.
#pragma once
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstdint>
#if defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <emmintrin.h>
#elif defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#endif

namespace dect2 {
namespace oqpsk {

typedef int32_t Vec8i __attribute__((vector_size(32)));
typedef uint32_t Vec8u __attribute__((vector_size(32)));
typedef uint64_t Vec4w __attribute__((vector_size(32)));

constexpr int kLag = 4;          // samples per chip
constexpr int kMean = 128;       // the running mean the chips are sliced against: 32 chips
constexpr int kWord = 64;        // samples per word of decisions; the block length of everything here
constexpr float kOne = 1048576.f;   // the phase steps as whole numbers (2^-20 rad): their running sum is exact and never drifts

DECT2_SIMD_BODY void sqrt8(float* p) {   // in place
#if defined(__SSE2__) && !defined(DECT2_NO_SIMD)
    _mm_storeu_ps(p, _mm_sqrt_ps(_mm_loadu_ps(p))); _mm_storeu_ps(p + 4, _mm_sqrt_ps(_mm_loadu_ps(p + 4)));
#elif defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
    vst1q_f32(p, vsqrtq_f32(vld1q_f32(p))); vst1q_f32(p + 4, vsqrtq_f32(vld1q_f32(p + 4)));
#else
    for (int i = 0; i < 8; i++) p[i] = std::sqrt(p[i]);
#endif
}

// bit i set where a[i] > b[i], i < 8
DECT2_SIMD_BODY uint32_t above8(const int32_t* a, const int32_t* b) {
#if defined(__SSE2__) && !defined(DECT2_NO_SIMD)
    const __m128i l = _mm_cmpgt_epi32(_mm_loadu_si128((const __m128i*)a), _mm_loadu_si128((const __m128i*)b));
    const __m128i h = _mm_cmpgt_epi32(_mm_loadu_si128((const __m128i*)(a + 4)), _mm_loadu_si128((const __m128i*)(b + 4)));
    return (uint32_t)_mm_movemask_ps(_mm_castsi128_ps(l)) | (uint32_t)_mm_movemask_ps(_mm_castsi128_ps(h)) << 4;
#elif defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
    const uint16x4_t l = vmovn_u32(vcgtq_s32(vld1q_s32(a), vld1q_s32(b))), h = vmovn_u32(vcgtq_s32(vld1q_s32(a + 4), vld1q_s32(b + 4)));
    static const uint16_t w[8] = {1, 2, 4, 8, 16, 32, 64, 128};
    return vaddvq_u16(vandq_u16(vcombine_u16(l, h), vld1q_u16(w)));
#else
    uint32_t m = 0;
    for (int i = 0; i < 8; i++) m |= (uint32_t)(a[i] > b[i]) << i;
    return m;
#endif
}

// The chip decisions of nw words of 64 samples. re / im: the samples, the kLag before them in front. q: kMean phase steps from the call before, then
// room for the new ones. sum: the sum of the last kMean steps. bits[w] bit i: the phase step over one chip that ends at sample 64 w + i lies above
// the mean of the last kMean steps. avg follows the mean size of the chip product (one pole, 1/256); anchor[w] is its value before word w, decay[i]
// the weight of sample i in the value after a word, keep the weight of the value before it.
DECT2_SIMD_BODY void sliceBody(const float* re, const float* im, size_t nw, int32_t* q, uint32_t& sum, uint64_t* bits, float& avg, float* anchor,
                               const float* decay, float keep) {
    const Vec8i absMask = Vec8i{} + 0x7fffffff, signMask = Vec8i{} + INT32_MIN;
    const Vec8f zero = {}, halfPi = zero + 1.57079632679f, pi8 = zero + 3.14159265359f, tiny = zero + 1e-37f;
    for (size_t w = 0; w < nw; w++) {
        const float *r = re + w * kWord, *m = im + w * kWord;
        int32_t* qw = q + kMean + w * kWord;
        Vec8f acc = zero;
        for (int i = 0; i < kWord; i += 8) {   // the angle of dsp/fast_phase.h, eight at a time
            Vec8f ar, ai, br, bi, dv;
            DECT2_VEC_LOAD(ar, r + i - kLag); DECT2_VEC_LOAD(ai, m + i - kLag); DECT2_VEC_LOAD(br, r + i); DECT2_VEC_LOAD(bi, m + i);
            const Vec8f yy = bi * ar - br * ai, xx = br * ar + bi * ai;
            const Vec8f ax = (Vec8f)((Vec8i)xx & absMask), ay = (Vec8f)((Vec8i)yy & absMask);
            const Vec8i steep = (Vec8i)(ay > ax);
            const Vec8f hi = (Vec8f)(((Vec8i)ay & steep) | ((Vec8i)ax & ~steep)), lo = (Vec8f)(((Vec8i)ax & steep) | ((Vec8i)ay & ~steep));
            const Vec8f a = lo / (hi + tiny), s = a * a;
            Vec8f v = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
            v = (Vec8f)(((Vec8i)(halfPi - v) & steep) | ((Vec8i)v & ~steep));
            const Vec8i left = (Vec8i)(xx < zero);
            v = (Vec8f)(((Vec8i)(pi8 - v) & left) | ((Vec8i)v & ~left));
            v = (Vec8f)((Vec8i)v ^ ((Vec8i)(yy < zero) & signMask));
            const Vec8i vi = __builtin_convertvector(v * kOne, Vec8i);
            std::memcpy(qw + i, &vi, sizeof vi);
            float mag[8];
            const Vec8f e = xx * xx + yy * yy;
            DECT2_VEC_STORE(mag, e);
            sqrt8(mag);
            Vec8f mg;
            DECT2_VEC_LOAD(mg, mag); DECT2_VEC_LOAD(dv, decay + i);
            acc += mg * dv;
        }
        anchor[w] = avg;
        float l[8];
        DECT2_VEC_STORE(l, acc);
        avg = avg * keep + (((l[0] + l[4]) + (l[1] + l[5])) + ((l[2] + l[6]) + (l[3] + l[7])));
        int32_t mean[kWord], scaled[kWord];
        uint32_t s = sum;
        for (int i = 0; i < kWord; i++) { s += (uint32_t)qw[i] - (uint32_t)qw[i - kMean]; mean[i] = (int32_t)s; }
        sum = s;
        for (int i = 0; i < kWord; i += 8) { Vec8u t; std::memcpy(&t, qw + i, sizeof t); t = t * (uint32_t)kMean; std::memcpy(scaled + i, &t, sizeof t); }
        uint64_t b = 0;
        for (int i = 0; i < kWord; i += 8) b |= (uint64_t)above8(scaled + i, mean + i) << i;
        bits[w] = b;
    }
    std::memmove(q, q + nw * kWord, sizeof(int32_t) * kMean);
}
DECT2_AVX2_DISPATCH(inline void, slice, (const float* re, const float* im, size_t nw, int32_t* q, uint32_t& sum, uint64_t* bits, float& avg, float* anchor, const float* decay, float keep), (re, im, nw, q, sum, bits, avg, anchor, decay, keep))

// Where the last 32 chips differ from `ref` (its bit k: the chip k before the newest) in at most 7 places: out[w] bit i for the chips that end at
// sample 64 w + i. bits needs the two words before in front. The 32 comparisons are added with carry-save adders: a sum is 7 or less exactly when
// none of the four groups of eight carries into the eights.
template <class V>
DECT2_SIMD_BODY void matchWords(const uint64_t* bits, uint32_t ref, uint64_t* out) {
    const auto csa = [](V& h, V& l, const V& a, const V& b, const V& c) __attribute__((always_inline)) { const V u = a ^ b, k = (a & b) | (u & c); l = u ^ c; h = k; };
    const auto chip = [&](V& a, int k) __attribute__((always_inline)) {   // (by reference: returning a vector would depend on the target)
        const int back = kLag * k / kWord, sh = kLag * k % kWord;
        V b;
        std::memcpy(&a, bits - back, sizeof a);
        if (sh) { std::memcpy(&b, bits - back - 1, sizeof b); a = (a << sh) | (b >> (kWord - sh)); }
        if (ref >> k & 1) a = ~a;
    };
    V ones = {}, twos = {}, fours = {}, over = {};
    for (int g = 0; g < 32; g += 8) {
        V ta, tb, fa, fb, e, c[8];
        for (int j = 0; j < 8; j++) chip(c[j], g + j);
        csa(ta, ones, ones, c[0], c[1]); csa(tb, ones, ones, c[2], c[3]); csa(fa, twos, twos, ta, tb);
        csa(ta, ones, ones, c[4], c[5]); csa(tb, ones, ones, c[6], c[7]); csa(fb, twos, twos, ta, tb);
        csa(e, fours, fours, fa, fb);
        over |= e;
    }
    over = ~over;
    std::memcpy(out, &over, sizeof over);
}
DECT2_SIMD_BODY void matchBody(const uint64_t* bits, uint32_t ref, uint64_t* out, size_t nw) {
    size_t w = 0;
    for (; w + 4 <= nw; w += 4) matchWords<Vec4w>(bits + w, ref, out + w);
    for (; w < nw; w++) matchWords<uint64_t>(bits + w, ref, out + w);
}
DECT2_AVX2_DISPATCH(inline void, match, (const uint64_t* bits, uint32_t ref, uint64_t* out, size_t nw), (bits, ref, out, nw))

// The scores of the 16 symbols: sc[s] = the sum of d[n][s] v[n] over the chips n = 1 .. 31
DECT2_SIMD_BODY void scoresBody(const float (*d)[16], const float* v, float* sc) {
    Vec8f a = {}, b = {}, x, y;
    for (int n = 1; n < 32; n++) { DECT2_VEC_LOAD(x, d[n]); DECT2_VEC_LOAD(y, d[n] + 8); a += x * v[n]; b += y * v[n]; }
    DECT2_VEC_STORE(sc, a); DECT2_VEC_STORE(sc + 8, b);
}
DECT2_AVX2_DISPATCH(inline void, scores, (const float (*d)[16], const float* v, float* sc), (d, v, sc))

// n complex samples split into re / im and turned by tr / ti times the phase (pr, pi); returns the sum of their squares, not finite when a sample is not
DECT2_SIMD_BODY float mixBody(const float* x, const float* tr, const float* ti, float pr, float pi, float* re, float* im, size_t n) {
    float a[8], b[8], pw[8] = {};
    size_t i = 0;
    Vec8f p = {};
    for (; i + 8 <= n; i += 8) {
        for (int k = 0; k < 8; k++) { a[k] = x[2 * (i + (size_t)k)]; b[k] = x[2 * (i + (size_t)k) + 1]; }
        Vec8f xr, xi, r, m;
        DECT2_VEC_LOAD(xr, a); DECT2_VEC_LOAD(xi, b);
        p += xr * xr + xi * xi;
        if (tr) {
            DECT2_VEC_LOAD(r, tr + i); DECT2_VEC_LOAD(m, ti + i);
            const Vec8f lr = r * pr - m * pi, li = r * pi + m * pr, t = xr * lr - xi * li;
            xi = xr * li + xi * lr; xr = t;
        }
        DECT2_VEC_STORE(re + i, xr); DECT2_VEC_STORE(im + i, xi);
    }
    DECT2_VEC_STORE(pw, p);
    for (; i < n; i++) {
        float xr = x[2 * i], xi = x[2 * i + 1];
        pw[0] += xr * xr + xi * xi;
        if (tr) { const float lr = tr[i] * pr - ti[i] * pi, li = tr[i] * pi + ti[i] * pr, t = xr * lr - xi * li; xi = xr * li + xi * lr; xr = t; }
        re[i] = xr; im[i] = xi;
    }
    return ((pw[0] + pw[4]) + (pw[1] + pw[5])) + ((pw[2] + pw[6]) + (pw[3] + pw[7]));
}
DECT2_AVX2_DISPATCH(inline float, mix, (const float* x, const float* tr, const float* ti, float pr, float pi, float* re, float* im, size_t n), (x, tr, ti, pr, pi, re, im, n))

} // namespace oqpsk
} // namespace dect2
