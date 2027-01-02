// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the cyclic-prefix detector (avroad_detect.cpp), written once for every processor: the channel filter of a signal that is not
// decimated, the products with the samples one symbol body earlier, and their sum over the prefix folded over the symbol period. The arrays are
// split (real and imaginary parts apart). Kernels that say so work in whole vectors and may read and write up to kPad elements past the count.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstring>
#if defined(__ARM_NEON) && defined(__aarch64__)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace dect2::avroad::prefix {

typedef float Vec4f __attribute__((vector_size(16)));
constexpr size_t kPad = 16;

DECT2_SIMD_BODY Vec4f sqrt4(Vec4f v) {   // written out: the compiler keeps a call for errno otherwise
#if defined(__ARM_NEON) && defined(__aarch64__)
    return (Vec4f)vsqrtq_f32((float32x4_t)v);
#elif defined(__SSE2__)
    return (Vec4f)_mm_sqrt_ps((__m128)v);
#else
    for (int i = 0; i < 4; i++) v[i] = std::sqrt(v[i]);
    return v;
#endif
}

// y[i] = sum over k < nt of h[k] x[i + k], h symmetric and nt odd. In whole vectors: x is read and y written up to kPad samples past n.
DECT2_SIMD_BODY void symFirBody(const cf32* x, const float* h, int nt, float* yr, float* yi, size_t n) {
    const int half = nt / 2;
    for (size_t i = 0; i < n; i += 16) {
        const float* a = reinterpret_cast<const float*>(x + i);
        const float* b = a + 2 * (nt - 1);
        Vec8f s0{}, s1{}, s2{}, s3{}, u, v;
        int k = 0;
#if defined(__ARM_NEON) && defined(__aarch64__)
        // Four pairs of taps at a time. Tap k + 2 needs the vectors of tap k moved by one, so the two share their loads, which are the limit here.
        float32x4_t q[8];
        for (auto& z : q) z = vdupq_n_f32(0.f);
        for (; k + 4 <= half; k += 4, a += 8, b -= 8)
            for (int o = 0; o < 2; o++) {
                const float *c = a + 2 * o, *d = b - 2 * o - 4;
                const float w = h[k + o], w2 = h[k + o + 2];
                float32x4_t c0 = vld1q_f32(c), d0 = vld1q_f32(d);
#pragma GCC unroll 8
                for (int j = 0; j < 8; j++) {
                    const float32x4_t c1 = vld1q_f32(c + 4 * j + 4), d1 = vld1q_f32(d + 4 * j + 4);
                    q[j] = vfmaq_n_f32(vfmaq_n_f32(q[j], vaddq_f32(c0, d1), w), vaddq_f32(c1, d0), w2);
                    c0 = c1; d0 = d1;
                }
            }
        std::memcpy(&s0, &q[0], sizeof s0); std::memcpy(&s1, &q[2], sizeof s1); std::memcpy(&s2, &q[4], sizeof s2); std::memcpy(&s3, &q[6], sizeof s3);
#endif
        for (; k < half; k++, a += 2, b -= 2) {   // the two taps of the same weight at once
            const float w = h[k];
            DECT2_VEC_LOAD(u, a); DECT2_VEC_LOAD(v, b); s0 += (u + v) * w;
            DECT2_VEC_LOAD(u, a + 8); DECT2_VEC_LOAD(v, b + 8); s1 += (u + v) * w;
            DECT2_VEC_LOAD(u, a + 16); DECT2_VEC_LOAD(v, b + 16); s2 += (u + v) * w;
            DECT2_VEC_LOAD(u, a + 24); DECT2_VEC_LOAD(v, b + 24); s3 += (u + v) * w;
        }
        const float w = h[half];
        DECT2_VEC_LOAD(u, a); s0 += u * w;
        DECT2_VEC_LOAD(u, a + 8); s1 += u * w;
        DECT2_VEC_LOAD(u, a + 16); s2 += u * w;
        DECT2_VEC_LOAD(u, a + 24); s3 += u * w;
        const Vec8f r0 = __builtin_shufflevector(s0, s1, 0, 2, 4, 6, 8, 10, 12, 14), r1 = __builtin_shufflevector(s2, s3, 0, 2, 4, 6, 8, 10, 12, 14);
        const Vec8f i0 = __builtin_shufflevector(s0, s1, 1, 3, 5, 7, 9, 11, 13, 15), i1 = __builtin_shufflevector(s2, s3, 1, 3, 5, 7, 9, 11, 13, 15);
        DECT2_VEC_STORE(yr + i, r0); DECT2_VEC_STORE(yr + i + 8, r1);
        DECT2_VEC_STORE(yi + i, i0); DECT2_VEC_STORE(yi + i + 8, i1);
    }
}
DECT2_AVX2_DISPATCH(inline void, symFir, (const cf32* x, const float* h, int nt, float* yr, float* yi, size_t n), (x, h, nt, yr, yi, n))

// p = y[t] conj(y[t - lag]) and the power of y[t]. In whole vectors: up to kPad elements past n are read and written.
DECT2_SIMD_BODY void lagProductBody(const float* yr, const float* yi, size_t lag, float* pr, float* pi, float* pw, size_t n) {
    for (size_t i = 0; i < n; i += 8) {
        Vec8f a, b, c, d;
        DECT2_VEC_LOAD(a, yr + i); DECT2_VEC_LOAD(b, yi + i);
        DECT2_VEC_LOAD(c, yr + i - lag); DECT2_VEC_LOAD(d, yi + i - lag);
        const Vec8f re = a * c + b * d, im = b * c - a * d, p = a * a + b * b;
        DECT2_VEC_STORE(pr + i, re); DECT2_VEC_STORE(pi + i, im); DECT2_VEC_STORE(pw + i, p);
    }
}

DECT2_SIMD_BODY float sumBody(const float* x, size_t n) {
    Vec8f s{}, v;
    size_t i = 0;
    for (; i + 8 <= n; i += 8) { DECT2_VEC_LOAD(v, x + i); s += v; }
    float r = ((s[0] + s[4]) + (s[1] + s[5])) + ((s[2] + s[6]) + (s[3] + s[7]));
    for (; i < n; i++) r += x[i];
    return r;
}

struct Fold { float *mag, *re, *im, *power; };   // one element for each sample of the symbol period

// S(t) = the sum of the last cp products (those before p[0] are read), and |S|, S and the power added to n consecutive elements of the fold.
// The sum starts afresh on every call: no rounding error stays behind a strong impulse.
DECT2_SIMD_BODY void foldSumsBody(const float* pr, const float* pi, const float* pw, size_t cp, const Fold& f, size_t n) {
    float sr = sumBody(pr - cp, cp), si = sumBody(pi - cp, cp);
    const auto load = [](const float* p) __attribute__((always_inline)) { Vec4f v; std::memcpy(&v, p, sizeof v); return v; };
    const auto add = [](float* p, Vec4f v) __attribute__((always_inline)) { Vec4f q; std::memcpy(&q, p, sizeof q); q += v; std::memcpy(p, &q, sizeof q); };
    const auto running = [](Vec4f d) __attribute__((always_inline)) {   // d0, d0 + d1, d0 + d1 + d2, d0 + d1 + d2 + d3
        const Vec4f z{};
        d += __builtin_shufflevector(z, d, 0, 4, 5, 6);
        d += __builtin_shufflevector(z, d, 0, 1, 4, 5);
        return d;
    };
    size_t i = 0;
    Vec4f cr = {sr, sr, sr, sr}, ci = {si, si, si, si};
    for (; i + 8 <= n; i += 8) {
        const Vec4f r0 = running(load(pr + i) - load(pr + i - cp)), i0 = running(load(pi + i) - load(pi + i - cp));
        Vec4f r1 = running(load(pr + i + 4) - load(pr + i + 4 - cp)), i1 = running(load(pi + i + 4) - load(pi + i + 4 - cp));
        r1 += __builtin_shufflevector(r0, r0, 3, 3, 3, 3); i1 += __builtin_shufflevector(i0, i0, 3, 3, 3, 3);
        const Vec4f a = cr + r0, b = ci + i0, c = cr + r1, d = ci + i1;
        cr += __builtin_shufflevector(r1, r1, 3, 3, 3, 3); ci += __builtin_shufflevector(i1, i1, 3, 3, 3, 3);
        add(f.mag + i, sqrt4(a * a + b * b)); add(f.mag + i + 4, sqrt4(c * c + d * d));
        add(f.re + i, a); add(f.re + i + 4, c);
        add(f.im + i, b); add(f.im + i + 4, d);
        add(f.power + i, load(pw + i)); add(f.power + i + 4, load(pw + i + 4));
    }
    sr = cr[0]; si = ci[0];
    for (; i < n; i++) {
        sr += pr[i] - pr[(ptrdiff_t)i - (ptrdiff_t)cp]; si += pi[i] - pi[(ptrdiff_t)i - (ptrdiff_t)cp];
        f.mag[i] += std::sqrt(sr * sr + si * si);
        f.re[i] += sr; f.im[i] += si; f.power[i] += pw[i];
    }
}

DECT2_AVX2_DISPATCH(inline void, lagProduct, (const float* yr, const float* yi, size_t lag, float* pr, float* pi, float* pw, size_t n), (yr, yi, lag, pr, pi, pw, n))
DECT2_AVX2_DISPATCH(inline void, foldSums, (const float* pr, const float* pi, const float* pw, size_t cp, const Fold& f, size_t n), (pr, pi, pw, cp, f, n))
DECT2_AVX2_DISPATCH(inline float, sum, (const float* x, size_t n), (x, n))

} // namespace dect2::avroad::prefix
