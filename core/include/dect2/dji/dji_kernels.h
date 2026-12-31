// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the DJI receiver, on split samples (the real parts in one array, the imaginary parts in another) so that the compiler can do several
// at once: mean power, splitting, mixing, the change of rate and the cyclic-prefix measure. For dji_rx.cpp only.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/dji/dji_dsp.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <vector>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace dect2::dji {
namespace {

typedef float Vec4f __attribute__((vector_size(16)));
inline Vec4f load4(const float* p) { Vec4f v; std::memcpy(&v, p, sizeof v); return v; }
inline void store4(float* p, Vec4f v) { std::memcpy(p, &v, sizeof v); }
inline float sum4(Vec4f v) { return (v[0] + v[1]) + (v[2] + v[3]); }
inline void storeSums(float* re, float* im, Vec4f a, Vec4f b) {   // the sums of the four lanes of a and of b
#if defined(__ARM_NEON) && defined(__aarch64__)
    *re = vaddvq_f32((float32x4_t)a);
    *im = vaddvq_f32((float32x4_t)b);
#elif defined(__SSE2__)
    const __m128 t = _mm_add_ps(_mm_unpacklo_ps((__m128)a, (__m128)b), _mm_unpackhi_ps((__m128)a, (__m128)b));
    const __m128 u = _mm_add_ps(t, _mm_movehl_ps(t, t));
    _mm_store_ss(re, u);
    _mm_store_ss(im, _mm_shuffle_ps(u, u, 1));
#else
    *re = sum4(a);
    *im = sum4(b);
#endif
}
inline Vec4f sqrt4(Vec4f v) {   // written out: the compiler keeps a call for errno otherwise
#if defined(__ARM_NEON) && defined(__aarch64__)
    return (Vec4f)vsqrtq_f32((float32x4_t)v);
#elif defined(__SSE2__)
    return (Vec4f)_mm_sqrt_ps((__m128)v);
#else
    for (int i = 0; i < 4; i++) v[i] = std::sqrt(v[i]);
    return v;
#endif
}

// the sum of the squares of n floats
DECT2_SIMD_BODY float sumSquaresBody(const float* x, size_t n) {
    Vec4f s[4] = {};
    size_t i = 0;
    for (; i + 16 <= n; i += 16) {
        const Vec4f a = load4(x + i), b = load4(x + i + 4), c = load4(x + i + 8), d = load4(x + i + 12);
        s[0] += a * a; s[1] += b * b; s[2] += c * c; s[3] += d * d;
    }
    float r = sum4((s[0] + s[1]) + (s[2] + s[3]));
    for (; i < n; i++) r += x[i] * x[i];
    return r;
}
DECT2_AVX2_DISPATCH(float, sumSquares, (const float* x, size_t n), (x, n))

DECT2_SIMD_BODY void splitSamplesBody(const float* __restrict v, size_t n, float* __restrict re, float* __restrict im) {
    for (size_t i = 0; i < n; i++) { re[i] = v[2 * i]; im[i] = v[2 * i + 1]; }
}
DECT2_AVX2_DISPATCH(void, splitSamples, (const float* v, size_t n, float* re, float* im), (v, n, re, im))

// o = (x[i] turned by tab[i] and by b)
DECT2_SIMD_BODY void turnBlockBody(const float* __restrict xr, const float* __restrict xi, const float* __restrict tr, const float* __restrict ti, float br, float bi,
                                   size_t n, float* __restrict yr, float* __restrict yi) {
    for (size_t i = 0; i < n; i++) {
        const float c = tr[i] * br - ti[i] * bi, s = tr[i] * bi + ti[i] * br;
        yr[i] = xr[i] * c - xi[i] * s;
        yi[i] = xr[i] * s + xi[i] * c;
    }
}
DECT2_AVX2_DISPATCH(void, turnBlock, (const float* xr, const float* xi, const float* tr, const float* ti, float br, float bi, size_t n, float* yr, float* yi),
                    (xr, xi, tr, ti, br, bi, n, yr, yi))

// y = x times exp(j 2 pi f n / rate), n from 0
inline void mixSplit(const float* xr, const float* xi, size_t n, double f, double rate, float* yr, float* yi) {
    constexpr size_t B = 256;
    float tr[B], ti[B];
    const double step = 2 * dect2::math::kPi * f / rate;
    struct Turn {
        double c = 1, s = 0;
        void by(double a, double b) { const double t = c * a - s * b; s = c * b + s * a; c = t; }
    } one, block;
    const double c1 = std::cos(step), s1 = std::sin(step), cB = std::cos(step * (double)B), sB = std::sin(step * (double)B);
    for (size_t i = 0; i < B; i++) { tr[i] = (float)one.c; ti[i] = (float)one.s; one.by(c1, s1); }
    for (size_t i = 0; i < n; i += B) {
        turnBlock(xr + i, xi + i, tr, ti, (float)block.c, (float)block.s, std::min(B, n - i), yr + i, yi + i);
        block.by(cB, sB);
    }
}

// n4: number of taps / 4
DECT2_SIMD_BODY void firLoop(const float* __restrict xr, const float* __restrict xi, const float* __restrict rows, int stride, int n4, uint32_t p, uint32_t q, size_t nOut,
                                float* __restrict yr, float* __restrict yi) {
    const size_t adv = p / q;
    const uint32_t rem = p % q;
    uint32_t ph = 0;
    size_t j = 0;
    for (size_t m = 0; m < nOut; m++) {
        const float* h = rows + (size_t)ph * (size_t)stride;
        Vec4f a = {}, b = {};
        for (int t = 0; t < n4; t++) {
            const Vec4f c = load4(h + 4 * t);
            a += c * load4(xr + j + 4 * t);
            b += c * load4(xi + j + 4 * t);
        }
        storeSums(yr + m, yi + m, a, b);
        j += adv; ph += rem;
        if (ph >= q) { ph -= q; j++; }
    }
}
DECT2_SIMD_BODY void firRunBody(const float* xr, const float* xi, const float* rows, int stride, int n4, uint32_t p, uint32_t q, size_t nOut, float* yr, float* yi) {
    // the two filter lengths of 20 Msps with a loop of known length
    if (n4 == 5) firLoop(xr, xi, rows, stride, 5, p, q, nOut, yr, yi);
    else if (n4 == 4) firLoop(xr, xi, rows, stride, 4, p, q, nOut, yr, yi);
    else firLoop(xr, xi, rows, stride, n4, p, q, nOut, yr, yi);
}
DECT2_AVX2_DISPATCH(void, firRun, (const float* xr, const float* xi, const float* rows, int stride, int n4, uint32_t p, uint32_t q, size_t nOut, float* yr, float* yi),
                    (xr, xi, rows, stride, n4, p, q, nOut, yr, yi))

// A Resampler from input position 0 on split samples. The two rates are nearly always a small ratio (20 to 15.36 Msps: 125 / 96), so the filter of each
// of the few positions between two samples is worked out once. At an odd rate it is worked out for each output.
class SplitResampler {
public:
    SplitResampler(double inRate, double outRate, double cutHz) : rs_(inRate, outRate, cutHz), step_(inRate / outRate), n4_((rs_.taps() + 3) / 4) {
        const uint64_t a = (uint64_t)std::llround(inRate), b = (uint64_t)std::llround(outRate), g = std::gcd(a, b);
        if (std::abs(inRate - (double)a) < 1e-3 && b / g <= 1024) {
            p_ = (uint32_t)(a / g); q_ = (uint32_t)(b / g);
            rows_.assign((size_t)q_ * (size_t)(4 * n4_), 0.f);
            for (uint32_t i = 0; i < q_; i++) row((double)i / q_, &rows_[(size_t)i * (size_t)(4 * n4_)]);
        }
    }
    size_t lead() const { return (size_t)(rs_.taps() / 2 - 1); }   // samples read before the first one,
    size_t trail() const { return (size_t)(4 * n4_ + 2); }         // and after the last one: the caller keeps zeros there
    void run(const float* xr, const float* xi, size_t nOut, float* yr, float* yi) const {
        xr -= lead(); xi -= lead();
        if (q_) { firRun(xr, xi, rows_.data(), 4 * n4_, n4_, p_, q_, nOut, yr, yi); return; }
        std::vector<float> h((size_t)(4 * n4_), 0.f);
        for (size_t m = 0; m < nOut; m++) {
            const double pos = (double)m * step_, fl = std::floor(pos);
            row(pos - fl, h.data());
            firRun(xr + (size_t)fl, xi + (size_t)fl, h.data(), 4 * n4_, n4_, 1, 1, 1, yr + m, yi + m);
        }
    }
private:
    void row(double frac, float* h) const {   // as in Resampler::run
        const double ph = frac * Resampler::kPhases;
        const int p0 = (int)ph;
        const float a = (float)(ph - p0);
        const float* h0 = rs_.phase(p0);
        const float* h1 = rs_.phase(p0 + 1);
        for (int t = 0; t < rs_.taps(); t++) h[t] = h0[t] + a * (h1[t] - h0[t]);
    }
    Resampler rs_;
    double step_;
    int n4_;
    uint32_t p_ = 0, q_ = 0;
    std::vector<float> rows_;
};

// x[i] conj(x[i + lag]) and the mean of the two powers
DECT2_SIMD_BODY void lagProductsBody(const float* __restrict xr, const float* __restrict xi, int lag, int n, float* __restrict pr, float* __restrict pi, float* __restrict e) {
    const float* yr = xr + lag;
    const float* yi = xi + lag;
    for (int i = 0; i < n; i++) {
        pr[i] = xr[i] * yr[i] + xi[i] * yi[i];
        pi[i] = xi[i] * yr[i] - xr[i] * yi[i];
        e[i] = 0.5f * ((xr[i] * xr[i] + xi[i] * xi[i]) + (yr[i] * yr[i] + yi[i] * yi[i]));
    }
}
DECT2_AVX2_DISPATCH(void, lagProducts, (const float* xr, const float* xi, int lag, int n, float* pr, float* pi, float* e), (xr, xi, lag, n, pr, pi, e))

// one symbol's sums over the prefix (from the running sums) at n alignments, added to num (magnitude) and den (power)
DECT2_SIMD_BODY void addPrefixBody(const float* __restrict pr, const float* __restrict pi, const float* __restrict e, int cp, int n, float* __restrict num, float* __restrict den) {
    int i = 0;
    for (; i + 4 <= n; i += 4) {
        const Vec4f a = load4(pr + i + cp) - load4(pr + i), b = load4(pi + i + cp) - load4(pi + i);
        store4(num + i, load4(num + i) + sqrt4(a * a + b * b));
        store4(den + i, load4(den + i) + (load4(e + i + cp) - load4(e + i)));
    }
    for (; i < n; i++) {
        const float a = pr[i + cp] - pr[i], b = pi[i + cp] - pi[i];
        num[i] += std::sqrt(a * a + b * b);
        den[i] += e[i + cp] - e[i];
    }
}
DECT2_AVX2_DISPATCH(void, addPrefix, (const float* pr, const float* pi, const float* e, int cp, int n, float* num, float* den), (pr, pi, e, cp, n, num, den))

DECT2_SIMD_BODY void addPowerBody(const float* __restrict re, const float* __restrict im, int n, float* __restrict p) {
    for (int i = 0; i < n; i++) p[i] += re[i] * re[i] + im[i] * im[i];
}
DECT2_AVX2_DISPATCH(void, addPower, (const float* re, const float* im, int n, float* p), (re, im, n, p))

DECT2_SIMD_BODY void windowSplitBody(const float* __restrict xr, const float* __restrict xi, const float* __restrict w, int n, float* __restrict yr, float* __restrict yi) {
    for (int i = 0; i < n; i++) { yr[i] = xr[i] * w[i]; yi[i] = xi[i] * w[i]; }
}
DECT2_AVX2_DISPATCH(void, windowSplit, (const float* xr, const float* xi, const float* w, int n, float* yr, float* yi), (xr, xi, w, n, yr, yi))

} // namespace
} // namespace dect2::dji
