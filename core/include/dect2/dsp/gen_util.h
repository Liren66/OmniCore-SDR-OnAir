// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Small helpers shared by the test signal generators of ATSC 1.0, ISDB-T and DVB-T: a table of Gaussian noise read from pseudo
// random positions (dect2::normal_distribution with a Mersenne twister costs more than all the rest of a cheap generator), and a
// dot product written with independent partial sums so that every compiler vectorises it.
#pragma once
#include <cmath>
#include "dect2/common/stable_random.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>
#include "dect2/common/mathconst.h"
#if (defined(__ARM_NEON) || defined(__aarch64__)) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#elif defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <emmintrin.h>
#endif

namespace dect2 {
namespace genutil {

// The frequency pulse of one bit of Gaussian FSK: a rectangle one bit long through the Gaussian filter of bandwidth-time product `bt` (0.5 for Bluetooth LE and the
// ANT sensors, 0.28 for VDL Mode 4), `tau` in bit units from the middle of the bit.
inline double gfskPulse(double tau, double bt) {
    const double sigma = std::sqrt(std::log(2.0)) / (2 * dect2::math::kPi * bt);
    const double k = 1 / (std::sqrt(2.0) * sigma);
    return 0.5 * (std::erf((tau + 0.5) * k) - std::erf((tau - 0.5) * k));
}

// `n` candidate pairs of the polar method at once: r holds 2 n values of the engine, out gets the accepted pairs (room for n pairs), the number of
// them is returned. The same steps as PortableNormal::operator() below, with the logarithm as a polynomial (Cephes logf, within 2 units of the last
// place) so that the compiler does eight at a time.
DECT2_SIMD_BODY int normalPairsBody(const uint32_t* r, int n, float sigma, float* out) {
    constexpr int kMax = 256;
    float u[kMax], v[kMax], s[kMax], f[kMax];
    for (int i = 0; i < n; i++) {   // the two halves convert exactly, so their sum is rounded once, as (float)r is
        const float a = (float)(int32_t)(r[2 * i] >> 16) * 65536.f + (float)(int32_t)(r[2 * i] & 0xffffu);
        const float b = (float)(int32_t)(r[2 * i + 1] >> 16) * 65536.f + (float)(int32_t)(r[2 * i + 1] & 0xffffu);
        u[i] = 2.f * (a * (1.f / 4294967296.f)) - 1.f;
        v[i] = 2.f * (b * (1.f / 4294967296.f)) - 1.f;
    }
    for (int i = 0; i < n; i++) { const float vv = v[i] * v[i]; s[i] = (float)((double)u[i] * (double)u[i] + (double)vv); }
    int32_t bits[kMax];
    std::memcpy(bits, s, (size_t)n * sizeof(float));
    float m[kMax];
    for (int i = 0; i < n; i++) f[i] = (float)((bits[i] >> 23) - 126);
    for (int i = 0; i < n; i++) bits[i] = (bits[i] & 0x7fffff) | 0x3f000000;
    std::memcpy(m, bits, (size_t)n * sizeof(float));
    for (int i = 0; i < n; i++) {
        const bool low = m[i] < 0.707106781186547524f;
        const float e = low ? f[i] - 1.f : f[i], x = low ? m[i] + m[i] - 1.f : m[i] - 1.f, z = x * x;
        float y = 7.0376836292e-2f;
        y = y * x - 1.1514610310e-1f; y = y * x + 1.1676998740e-1f; y = y * x - 1.2420140846e-1f; y = y * x + 1.4249322787e-1f;
        y = y * x - 1.6668057665e-1f; y = y * x + 2.0000714765e-1f; y = y * x - 2.4999993993e-1f; y = y * x + 3.3333331174e-1f;
        y = y * x * z - 2.12194440e-4f * e - 0.5f * z;
        f[i] = -2.f * (x + y + 0.693359375f * e) / s[i];
    }
    int i = 0;
#if (defined(__ARM_NEON) || defined(__aarch64__)) && !defined(DECT2_NO_SIMD)
    for (; i + 4 <= n; i += 4) vst1q_f32(f + i, vsqrtq_f32(vmaxq_f32(vld1q_f32(f + i), vdupq_n_f32(0.f))));
#elif defined(__SSE2__) && !defined(DECT2_NO_SIMD)
    for (; i + 4 <= n; i += 4) _mm_storeu_ps(f + i, _mm_sqrt_ps(_mm_max_ps(_mm_loadu_ps(f + i), _mm_setzero_ps())));
#endif
    for (; i < n; i++) f[i] = std::sqrt(std::max(f[i], 0.f));
    int k = 0;
    for (i = 0; i < n; i++) {   // a refused pair is written over by the next one
        out[2 * k] = u[i] * f[i] * sigma;
        out[2 * k + 1] = v[i] * f[i] * sigma;
        k += (int)(s[i] <= 1.f) & (int)(s[i] != 0.f);
    }
    return k;
}
DECT2_AVX2_DISPATCH(inline int, normalPairs, (const uint32_t* r, int n, float sigma, float* out), (r, n, sigma, out))

// Gaussian values that are the same with every standard library: dect2::normal_distribution is not (libc++ and libstdc++
// give different sequences), so tests tuned on macOS met other noise on Linux. This is libc++'s algorithm (Marsaglia's
// polar method) written out, with the fused multiply-add clang uses on arm64, so it gives macOS's values bit for bit.
class PortableNormal {
public:
    explicit PortableNormal(float sigma = 1.f) : sigma_(sigma) {}
    float operator()(std::mt19937& rng) {
        if (have_) { have_ = false; return spare_ * sigma_; }
        float u, v, s;
        do {
            u = 2.f * ((float)rng() / 4294967296.f) + -1.f;
            v = 2.f * ((float)rng() / 4294967296.f) + -1.f;
            // fma(u, u, v * v) without the library call it is on a processor built for the x86-64 baseline: u and v are multiples of 2^-24, so
            // the sum is a multiple of 2^-48 below 4 and exact in a double, and the one rounding is the cast's, as in the fused operation
            const float vv = v * v;
            s = (float)((double)u * (double)u + (double)vv);
        } while (s > 1.f || s == 0.f);
        const float f = std::sqrt(-2.f * std::log(s) / s);
        spare_ = v * f; have_ = true;
        return u * f * sigma_;
    }
    // v[i] += noise for n values, the first of each pair on the real part: the draws of the same number of calls in that order, several times faster.
    // Never draws more than that, so the engine goes on from where the calls would have left it.
    void add(std::complex<float>* v, size_t n, std::mt19937& rng) {
        if (have_) { for (size_t i = 0; i < n; i++) { const float re = (*this)(rng); v[i] += std::complex<float>(re, (*this)(rng)); } return; }
        uint32_t r[512];
        float g[512];
        while (n > 0) {
            const int want = (int)std::min<size_t>(n, 256);   // a refused pair is asked for again in the next round
            for (int i = 0; i < 2 * want; i++) r[i] = (uint32_t)rng();
            const int got = normalPairs(r, want, sigma_, g);
            float* d = reinterpret_cast<float*>(v);
            for (int i = 0; i < 2 * got; i++) d[i] += g[i];
            v += got; n -= (size_t)got;
        }
    }
private:
    float sigma_, spare_ = 0.f;
    bool have_ = false;
};

// e^(j phase) from a 4096-entry table with linear interpolation, for generators that need a sine and a cosine of a varying phase every
// sample (FM, FSK): the error is below 3e-7 (spurs under -130 dBc), at a fraction of the cost of std::sin + std::cos in double.
// The phase is in radians, any value (wrapped here).
inline std::complex<float> fastPolar(double phase) {
    constexpr int kN = 4096;
    static const std::vector<std::complex<float>> t = [] {
        std::vector<std::complex<float>> v(kN + 1);
        for (int i = 0; i <= kN; i++) v[(size_t)i] = std::polar(1.f, (float)(2 * dect2::math::kPi * i / kN));
        return v;
    }();
    float u = (float)(phase * (kN / (2 * dect2::math::kPi)));
    if (u < 0.f || u >= (float)kN) u -= std::floor(u * (1.f / kN)) * kN;   // most callers keep the phase within one turn: no floor then
    int i = (int)u;
    if (i >= kN) i = kN - 1;
    const float f = u - (float)i;
    const std::complex<float> a = t[(size_t)i], b = t[(size_t)i + 1];
    return a + (b - a) * f;
}

// white Gaussian noise, unit variance per real component, one table shared by every generator
inline const std::vector<std::complex<float>>& noiseTable() {
    static const std::vector<std::complex<float>> t = [] {
        std::vector<std::complex<float>> v((size_t)1 << 19);
        std::mt19937 rng(20240611);
        PortableNormal nd;
        // one value at a time, with the library's logarithm: made once, so the block form (a polynomial within 2 units of the last place) would
        // save nothing here and only change the noise of every test that reads this table
        for (auto& x : v) { const float re = nd(rng); x = std::complex<float>(re, nd(rng)); }
        return v;
    }();
    return t;
}

// Reads the table from a new pseudo random start every 4096 values.
class NoiseSource {
public:
    explicit NoiseSource(uint32_t seed = 1) : state_(seed * 2654435761u + 0x9E3779B9u) { if (!state_) state_ = 1; }
    // v[i] += sigma * noise, for n values
    void add(std::complex<float>* v, size_t n, float sigma) {
        const auto& t = noiseTable();
        const size_t mask = t.size() - 1;
        size_t i = 0;
        while (i < n) {
            if (left_ == 0) {
                state_ ^= state_ << 13; state_ ^= state_ >> 17; state_ ^= state_ << 5;
                pos_ = (size_t)(state_ & mask);
                left_ = 4096;
            }
            size_t run = n - i < left_ ? n - i : left_;
            if (pos_ + run > t.size()) run = t.size() - pos_;
            const std::complex<float>* src = &t[pos_];
            float* d = reinterpret_cast<float*>(v + i);
            const float* s = reinterpret_cast<const float*>(src);
            for (size_t k = 0; k < 2 * run; k++) d[k] += sigma * s[k];
            i += run; pos_ += run; left_ -= run;
            if (pos_ >= t.size()) pos_ = 0;
        }
    }
    // one value
    std::complex<float> next(float sigma) {
        std::complex<float> v(0.f, 0.f);
        add(&v, 1, sigma);
        return v;
    }
private:
    uint32_t state_;
    size_t pos_ = 0, left_ = 0;
};

// sum_i h[i] * a[i] and sum_i h[i] * b[i]. NEON and SSE2 where available (the same pattern as core/src/dvbs/dvbs_simd.h), plain code
// with independent partial sums elsewhere.
inline void dot2(const float* h, const float* a, const float* b, int n, float* out) {
    int i = 0;
#if (defined(__ARM_NEON) || defined(__aarch64__)) && !defined(DECT2_NO_SIMD)
    float32x4_t s0 = vdupq_n_f32(0), s1 = s0, t0 = s0, t1 = s0;
    for (; i + 8 <= n; i += 8) {
        const float32x4_t ha = vld1q_f32(h + i), hb = vld1q_f32(h + i + 4);
        s0 = vfmaq_f32(s0, ha, vld1q_f32(a + i)); t0 = vfmaq_f32(t0, hb, vld1q_f32(a + i + 4));
        s1 = vfmaq_f32(s1, ha, vld1q_f32(b + i)); t1 = vfmaq_f32(t1, hb, vld1q_f32(b + i + 4));
    }
    float ra = vaddvq_f32(vaddq_f32(s0, t0)), rb = vaddvq_f32(vaddq_f32(s1, t1));
#elif defined(__SSE2__) && !defined(DECT2_NO_SIMD)
    __m128 s0 = _mm_setzero_ps(), s1 = s0, t0 = s0, t1 = s0;
    for (; i + 8 <= n; i += 8) {
        const __m128 ha = _mm_loadu_ps(h + i), hb = _mm_loadu_ps(h + i + 4);
        s0 = _mm_add_ps(s0, _mm_mul_ps(ha, _mm_loadu_ps(a + i))); t0 = _mm_add_ps(t0, _mm_mul_ps(hb, _mm_loadu_ps(a + i + 4)));
        s1 = _mm_add_ps(s1, _mm_mul_ps(ha, _mm_loadu_ps(b + i))); t1 = _mm_add_ps(t1, _mm_mul_ps(hb, _mm_loadu_ps(b + i + 4)));
    }
    float fa[4], fb[4];
    _mm_storeu_ps(fa, _mm_add_ps(s0, t0)); _mm_storeu_ps(fb, _mm_add_ps(s1, t1));
    float ra = (fa[0] + fa[2]) + (fa[1] + fa[3]), rb = (fb[0] + fb[2]) + (fb[1] + fb[3]);
#else
    float sa[8] = {}, sb[8] = {};
    for (; i + 8 <= n; i += 8)
        for (int l = 0; l < 8; l++) { sa[l] += h[i + l] * a[i + l]; sb[l] += h[i + l] * b[i + l]; }
    float ra = ((sa[0] + sa[4]) + (sa[1] + sa[5])) + ((sa[2] + sa[6]) + (sa[3] + sa[7]));
    float rb = ((sb[0] + sb[4]) + (sb[1] + sb[5])) + ((sb[2] + sb[6]) + (sb[3] + sb[7]));
#endif
    for (; i < n; i++) { ra += h[i] * a[i]; rb += h[i] * b[i]; }
    out[0] = ra; out[1] = rb;
}

} // namespace genutil
} // namespace dect2
