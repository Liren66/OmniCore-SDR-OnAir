// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The block loops of the Bluetooth LE receiver (ble_rx.cpp), each compiled for the baseline and for AVX2 (dect2/dsp/simd.h).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#if defined(__x86_64__)
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace dect2::ble {

// Samples beyond this (and values that are not a number) are taken for broken and count as zero: everything after the mixer stays finite in float
constexpr float kMaxSample = 1e8f;

DECT2_SIMD_BODY float hsum8(const Vec8f& v) {
#if defined(__x86_64__)
    float f[8]; DECT2_VEC_STORE(f, v);
    const __m128 a = _mm_add_ps(_mm_loadu_ps(f), _mm_loadu_ps(f + 4)), b = _mm_add_ps(a, _mm_movehl_ps(a, a));
    return _mm_cvtss_f32(_mm_add_ss(b, _mm_shuffle_ps(b, b, 1)));
#elif defined(__aarch64__)
    float32x4x2_t f; std::memcpy(&f, &v, sizeof f);
    return vaddvq_f32(vaddq_f32(f.val[0], f.val[1]));
#else
    return ((v[0] + v[4]) + (v[1] + v[5])) + ((v[2] + v[6]) + (v[3] + v[7]));
#endif
}

// The input times the mixer's table st (re, im interleaved), split into real and imaginary parts
DECT2_SIMD_BODY void mixBody(const float* __restrict x, const float* __restrict st, float* __restrict rr, float* __restrict ri, int n) {
    for (int j = 0; j < n; j++) {
        float re = x[2 * j], im = x[2 * j + 1];
        const bool ok = ((int)(std::fabs(re) <= kMaxSample) & (int)(std::fabs(im) <= kMaxSample)) != 0;   // && would keep the loop from being vectorised
        re = ok ? re : 0.f; im = ok ? im : 0.f;
        rr[j] = re * st[2 * j] - im * st[2 * j + 1];
        ri[j] = re * st[2 * j + 1] + im * st[2 * j];
    }
}
DECT2_AVX2_DISPATCH(inline void, mix, (const float* __restrict x, const float* __restrict st, float* __restrict rr, float* __restrict ri, int n), (x, st, rr, ri, n))

// Sum of the squares
DECT2_SIMD_BODY float energyBody(const float* a, int n) {
    Vec8f s0 = {}, s1 = {}, u, v;
    int i = 0;
    for (; i + 16 <= n; i += 16) { DECT2_VEC_LOAD(u, a + i); DECT2_VEC_LOAD(v, a + i + 8); s0 += u * u; s1 += v * v; }
    s0 += s1;
    float s = hsum8(s0);
    for (; i < n; i++) s += a[i] * a[i];
    return s;
}
DECT2_AVX2_DISPATCH(inline float, energy, (const float* a, int n), (a, n))

// The power of each sample
DECT2_SIMD_BODY void powerBody(const float* __restrict a, const float* __restrict b, float* __restrict p, int n) { for (int k = 0; k < n; k++) p[k] = a[k] * a[k] + b[k] * b[k]; }
DECT2_AVX2_DISPATCH(inline void, power, (const float* __restrict a, const float* __restrict b, float* __restrict p, int n), (a, b, p, n))

// out[k] = sum h[t] x[k D + t] for both parts, h of n taps padded with zeros to a multiple of 8
DECT2_SIMD_BODY void decimateBody(const float* h, int n, const float* a, const float* b, int D, float* oa, float* ob, int cnt) {
    for (int k = 0; k < cnt; k++, a += D, b += D) {
        Vec8f sa = {}, sb = {}, c, u, v;
        for (int t = 0; t < n; t += 8) { DECT2_VEC_LOAD(c, h + t); DECT2_VEC_LOAD(u, a + t); DECT2_VEC_LOAD(v, b + t); sa += c * u; sb += c * v; }
        oa[k] = hsum8(sa); ob[k] = hsum8(sb);
    }
}
DECT2_AVX2_DISPATCH(inline void, decimate, (const float* h, int n, const float* a, const float* b, int D, float* oa, float* ob, int cnt), (h, n, a, b, D, oa, ob, cnt))

// A symmetric filter of 2 c + 1 taps at every sample: 16 outputs at a time (cnt rounded up: both buffers have the room), no sums across a vector
DECT2_SIMD_BODY void firSymBody(const float* h, int c, const float* x, float* out, int cnt) {
    for (int k = 0; k < cnt; k += 16, x += 16) {
        Vec8f a, b, p, q;
        DECT2_VEC_LOAD(p, x + c); DECT2_VEC_LOAD(q, x + c + 8);
        a = p * h[c]; b = q * h[c];
        for (int t = 0; t < c; t++) {
            DECT2_VEC_LOAD(p, x + t); DECT2_VEC_LOAD(q, x + 2 * c - t); a += (p + q) * h[t];
            DECT2_VEC_LOAD(p, x + t + 8); DECT2_VEC_LOAD(q, x + 2 * c - t + 8); b += (p + q) * h[t];
        }
        DECT2_VEC_STORE(out + k, a); DECT2_VEC_STORE(out + k + 8, b);
    }
}
DECT2_AVX2_DISPATCH(inline void, firSym, (const float* h, int c, const float* x, float* out, int cnt), (h, c, x, out, cnt))

// All of them turned by the phase (c, s)
DECT2_SIMD_BODY void rotateBody(float* __restrict a, float* __restrict b, float c, float s, int n) {
    for (int k = 0; k < n; k++) { const float u = a[k], v = b[k]; a[k] = u * c - v * s; b[k] = u * s + v * c; }
}
DECT2_AVX2_DISPATCH(inline void, rotate, (float* __restrict a, float* __restrict b, float c, float s, int n), (a, b, c, s, n))

// The instantaneous frequency, the angle of y[j] conj(y[j - 1]) times kf, rounded to an integer. The angle to about 1e-6 rad: a minimax polynomial for
// atan on [0, 1] and the octant.
DECT2_SIMD_BODY void discriminateBody(const float* __restrict yr, const float* __restrict yi, float kf, int32_t* __restrict fz, int n) {
    for (int j = 0; j < n; j++) {
        const float x = yr[j] * yr[j - 1] + yi[j] * yi[j - 1], y = yi[j] * yr[j - 1] - yr[j] * yi[j - 1];
        const float ax = std::fabs(x), ay = std::fabs(y);
        const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        const float a = mn / (mx > 1e-30f ? mx : 1e-30f);
        const float q = a * a;
        float r = a * (0.99997726f + q * (-0.33262347f + q * (0.19354346f + q * (-0.11643287f + q * (0.05265332f + q * -0.01172120f)))));
        r = ay > ax ? 1.57079632679f - r : r;
        r = x < 0 ? 3.14159265359f - r : r;
        r = y < 0 ? -r : r;
        fz[j] = (int32_t)(r * kf);
    }
}
DECT2_AVX2_DISPATCH(inline void, discriminate, (const float* __restrict yr, const float* __restrict yi, float kf, int32_t* __restrict fz, int n), (yr, yi, kf, fz, n))

// The sum of the last four (three samples of the past before fz)
DECT2_SIMD_BODY void boxBody(const int32_t* __restrict fz, int32_t* __restrict s, int n) {
    for (int j = 0; j < n; j++) s[j] = fz[j] + fz[j - 1] + fz[j - 2] + fz[j - 3];
}
DECT2_AVX2_DISPATCH(inline void, box, (const int32_t* __restrict fz, int32_t* __restrict s, int n), (fz, s, n))

// The slicer against the running mean: mean is the sum of the len samples before s[0] (they are there to be read) and is returned moved on by n (a multiple
// of 8, at most 320); cmp[j] < 0 where s[j - lag] is above the mean of the len samples that end with s[j] (lag up to len). The sum moves on by eight at a time.
DECT2_SIMD_BODY int32_t sliceBody(const int32_t* __restrict s, int len, int lag, int32_t mean, int32_t* __restrict cmp, int n) {
    typedef int32_t Vec8i __attribute__((vector_size(32)));
    int32_t d1[8 + 320], d2[8 + 320], d4[8 + 320];          // the change at each sample, over two samples, over four
    for (int j = 0; j < 8; j++) d1[j] = d2[j] = d4[j] = 0;
    int32_t* const a = d1 + 8; int32_t* const b = d2 + 8; int32_t* const c = d4 + 8;
    for (int j = 0; j < n; j++) a[j] = s[j] - s[j - len];
    for (int j = 0; j < n; j++) b[j] = a[j] + a[j - 1];
    for (int j = 0; j < n; j++) c[j] = b[j] + b[j - 2];
    Vec8i m = Vec8i{} + mean, u, v;
    for (int j = 0; j < n; j += 8) {
        std::memcpy(&u, c + j, sizeof u); std::memcpy(&v, c + j - 4, sizeof v); m += u + v;
        std::memcpy(&u, s + j - lag, sizeof u);
        const Vec8i r = m - u * len;
        std::memcpy(cmp + j, &r, sizeof r);
    }
    return m[7];
}
DECT2_AVX2_DISPATCH(inline int32_t, slice, (const int32_t* __restrict s, int len, int lag, int32_t mean, int32_t* __restrict cmp, int n), (s, len, lag, mean, cmp, n))

// Bit k: v[k] < 0, k = 0 .. 63
inline uint64_t signBits64(const int32_t* v) {
    uint64_t w = 0;
#if defined(__x86_64__)
    for (int k = 0; k < 4; k++, v += 16) {
        const __m128i* p = reinterpret_cast<const __m128i*>(v);
        const __m128i a = _mm_packs_epi32(_mm_loadu_si128(p), _mm_loadu_si128(p + 1)), b = _mm_packs_epi32(_mm_loadu_si128(p + 2), _mm_loadu_si128(p + 3));
        w |= (uint64_t)(uint32_t)_mm_movemask_epi8(_mm_packs_epi16(a, b)) << (16 * k);
    }
#elif defined(__aarch64__)
    static const uint8_t bit[16] = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
    const uint8x16_t m = vld1q_u8(bit);
    uint8x16_t r[4];
    for (int k = 0; k < 4; k++, v += 16) {   // the top half of each value, twice, then the sign of the byte
        const int16x8_t a = vuzp2q_s16(vreinterpretq_s16_s32(vld1q_s32(v)), vreinterpretq_s16_s32(vld1q_s32(v + 4)));
        const int16x8_t b = vuzp2q_s16(vreinterpretq_s16_s32(vld1q_s32(v + 8)), vreinterpretq_s16_s32(vld1q_s32(v + 12)));
        r[k] = vandq_u8(vcltzq_s8(vuzp2q_s8(vreinterpretq_s8_s16(a), vreinterpretq_s8_s16(b))), m);
    }
    const uint8x16_t p = vpaddq_u8(vpaddq_u8(r[0], r[1]), vpaddq_u8(r[2], r[3]));
    w = vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(p, p)), 0);
#else
    for (int k = 0; k < 64; k++) w |= (uint64_t)(v[k] < 0) << k;
#endif
    return w;
}

// The access address aa at four samples a bit in the hard bits of 64 positions (w; h1 the 64 before them, h0 those before h1), all positions at a time: a
// counter of the wrong bits that stops at two, as a bit in each of two words. Bit b of the result: the address ends at position b with one wrong bit at most;
// then bit b of one: with one.
inline uint64_t matchAddress(uint32_t aa, uint64_t w, uint64_t h1, uint64_t h0, uint64_t& one) {
    uint64_t two = 0;
    one = 0;
    for (int k = 31; k >= 0 && ~two; k--) {   // bit k of the access address came 31 - k bits before its end
        const int sh = 4 * (31 - k);
        const uint64_t v = sh == 0 ? w : sh < 64 ? w << sh | h1 >> (64 - sh) : sh == 64 ? h1 : h1 << (sh - 64) | h0 >> (128 - sh);
        const uint64_t e = v ^ (0 - (uint64_t)(~aa >> k & 1)) ^ ~0ull;
        two |= one & e; one |= e;
    }
    return ~two;
}

} // namespace dect2::ble
