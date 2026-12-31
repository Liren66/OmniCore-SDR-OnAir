// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The power spectrum of the DTR receiver (dtr_rx.cpp): a forward FFT of 64 ... 8192 points that gives only |X|^2 and leaves the bins in the order they come
// out, with a table that says where each is. No bit reversal and vectors in every stage with every compiler: the samples are eight interleaved
// transforms of n / 8 points (one per vector lane, radix 4), and the last stage joins the lanes. The receiver spends nearly all its time here.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstring>
#include <vector>
#if defined(__x86_64__)
#include <xmmintrin.h>
#elif defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace dect2::dtr {

// Rows and columns of 4 x 4 values swapped; a and o are 8 values from row to row
DECT2_SIMD_BODY void transpose4(const float* a, float* o) {
#if defined(__x86_64__)
    __m128 r0 = _mm_loadu_ps(a), r1 = _mm_loadu_ps(a + 8), r2 = _mm_loadu_ps(a + 16), r3 = _mm_loadu_ps(a + 24);
    _MM_TRANSPOSE4_PS(r0, r1, r2, r3);
    _mm_storeu_ps(o, r0); _mm_storeu_ps(o + 8, r1); _mm_storeu_ps(o + 16, r2); _mm_storeu_ps(o + 24, r3);
#elif defined(__ARM_NEON)
    const float32x4x2_t p = vtrnq_f32(vld1q_f32(a), vld1q_f32(a + 8)), q = vtrnq_f32(vld1q_f32(a + 16), vld1q_f32(a + 24));
    vst1q_f32(o, vcombine_f32(vget_low_f32(p.val[0]), vget_low_f32(q.val[0])));
    vst1q_f32(o + 8, vcombine_f32(vget_low_f32(p.val[1]), vget_low_f32(q.val[1])));
    vst1q_f32(o + 16, vcombine_f32(vget_high_f32(p.val[0]), vget_high_f32(q.val[0])));
    vst1q_f32(o + 24, vcombine_f32(vget_high_f32(p.val[1]), vget_high_f32(q.val[1])));
#else
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) o[8 * c + r] = a[8 * r + c];
#endif
}
DECT2_SIMD_BODY void transpose8(const float* a, float* o) {
    transpose4(a, o); transpose4(a + 4, o + 32); transpose4(a + 32, o + 4); transpose4(a + 36, o + 36);
}

// The lanes' transforms, in place: m points of 8 floats. w: per stage of quarter length h the h factors w^j, w^2j, w^3j (6 floats each)
DECT2_SIMD_BODY void lanesBody(float* re, float* im, int m, const float* w) {
    int len = m;
    for (; len >= 4; len /= 4) {
        const int h = len / 4;
        const size_t s = 8 * (size_t)h;
        for (int j = 0; j < h; j++, w += 6)
            for (int i = j; i < m; i += len) {
                float *r = re + 8 * (size_t)i, *q = im + 8 * (size_t)i;
                Vec8f ar, ai, br, bi, cr, ci, dr, di;
                DECT2_VEC_LOAD(ar, r); DECT2_VEC_LOAD(br, r + s); DECT2_VEC_LOAD(cr, r + 2 * s); DECT2_VEC_LOAD(dr, r + 3 * s);
                DECT2_VEC_LOAD(ai, q); DECT2_VEC_LOAD(bi, q + s); DECT2_VEC_LOAD(ci, q + 2 * s); DECT2_VEC_LOAD(di, q + 3 * s);
                const Vec8f t0r = ar + cr, t0i = ai + ci, t1r = ar - cr, t1i = ai - ci, t2r = br + dr, t2i = bi + di, t3r = bi - di, t3i = dr - br;
                const Vec8f y1r = t1r + t3r, y1i = t1i + t3i, y2r = t0r - t2r, y2i = t0i - t2i, y3r = t1r - t3r, y3i = t1i - t3i;
                ar = t0r + t2r; ai = t0i + t2i;
                br = y1r * w[0] - y1i * w[1]; bi = y1r * w[1] + y1i * w[0];
                cr = y2r * w[2] - y2i * w[3]; ci = y2r * w[3] + y2i * w[2];
                dr = y3r * w[4] - y3i * w[5]; di = y3r * w[5] + y3i * w[4];
                DECT2_VEC_STORE(r, ar); DECT2_VEC_STORE(r + s, br); DECT2_VEC_STORE(r + 2 * s, cr); DECT2_VEC_STORE(r + 3 * s, dr);
                DECT2_VEC_STORE(q, ai); DECT2_VEC_STORE(q + s, bi); DECT2_VEC_STORE(q + 2 * s, ci); DECT2_VEC_STORE(q + 3 * s, di);
            }
    }
    if (len == 2)
        for (int i = 0; i < m; i += 2)
            for (float* x : {re + 8 * (size_t)i, im + 8 * (size_t)i}) {
                Vec8f a, b; DECT2_VEC_LOAD(a, x); DECT2_VEC_LOAD(b, x + 8);
                const Vec8f u = a + b, v = a - b;
                DECT2_VEC_STORE(x, u); DECT2_VEC_STORE(x + 8, v);
            }
}
DECT2_AVX2_DISPATCH(inline void, lanes, (float* re, float* im, int m, const float* w), (re, im, m, w))

// Joins the lanes, eight positions at a time, and writes the powers. tw: the lanes' factors, re and im of each position
DECT2_SIMD_BODY void joinBody(const float* re, const float* im, const float* tw, float* pw, int m) {
    constexpr float c = 0.70710678f;
    for (int p = 0; p < m; p += 8, re += 64, im += 64, tw += 128, pw += 64) {
        float a[64], b[64], ta[64], tb[64];
        for (int k = 0; k < 8; k++) {
            Vec8f xr, xi, wr, wi;
            DECT2_VEC_LOAD(xr, re + 8 * k); DECT2_VEC_LOAD(xi, im + 8 * k); DECT2_VEC_LOAD(wr, tw + 16 * k); DECT2_VEC_LOAD(wi, tw + 16 * k + 8);
            const Vec8f yr = xr * wr - xi * wi, yi = xr * wi + xi * wr;
            DECT2_VEC_STORE(a + 8 * k, yr); DECT2_VEC_STORE(b + 8 * k, yi);
        }
        transpose8(a, ta); transpose8(b, tb);
        Vec8f zr[8], zi[8];
        for (int l = 0; l < 4; l++) {
            Vec8f ur, ui, vr, vi;
            DECT2_VEC_LOAD(ur, ta + 8 * l); DECT2_VEC_LOAD(ui, tb + 8 * l); DECT2_VEC_LOAD(vr, ta + 8 * l + 32); DECT2_VEC_LOAD(vi, tb + 8 * l + 32);
            zr[l] = ur + vr; zi[l] = ui + vi; zr[l + 4] = ur - vr; zi[l + 4] = ui - vi;
        }
        const Vec8f r5 = zr[5], r6 = zr[6], r7 = zr[7];
        zr[5] = (r5 + zi[5]) * c; zi[5] = (zi[5] - r5) * c;
        zr[6] = zi[6]; zi[6] = -r6;
        zr[7] = (zi[7] - r7) * c; zi[7] = -(zi[7] + r7) * c;
        for (int o = 0; o < 2; o++) {
            const Vec8f *x = zr + 4 * o, *y = zi + 4 * o;
            const Vec8f ar = x[0] + x[2], ai = y[0] + y[2], br = x[0] - x[2], bi = y[0] - y[2], cr = x[1] + x[3], ci = y[1] + y[3], dr = y[1] - y[3], di = x[3] - x[1];
            const Vec8f q0r = ar + cr, q0i = ai + ci, q1r = br + dr, q1i = bi + di, q2r = ar - cr, q2i = ai - ci, q3r = br - dr, q3i = bi - di;
            const Vec8f p0 = q0r * q0r + q0i * q0i, p1 = q1r * q1r + q1i * q1i, p2 = q2r * q2r + q2i * q2i, p3 = q3r * q3r + q3i * q3i;
            DECT2_VEC_STORE(pw + 8 * o, p0); DECT2_VEC_STORE(pw + 8 * (o + 2), p1); DECT2_VEC_STORE(pw + 8 * (o + 4), p2); DECT2_VEC_STORE(pw + 8 * (o + 6), p3);
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, join, (const float* re, const float* im, const float* tw, float* pw, int m), (re, im, tw, pw, m))

class PowerFft {
public:
    // n: a power of two, 64 at least
    void init(int n) {
        m_ = n / 8; w_.clear();
        std::vector<int> freq(1, 0);                 // freq[p]: the bin of a lane's transform at position p, built from the first stage on
        int step = 1;
        for (int len = m_; len > 1;) {
            const int radix = len >= 4 ? 4 : 2, h = len / radix;
            if (radix == 4)
                for (int j = 0; j < h; j++)
                    for (int q = 1; q < 4; q++) { const double a = -2 * math::kPi * q * j / len; w_.push_back((float)std::cos(a)); w_.push_back((float)std::sin(a)); }
            std::vector<int> f;
            for (int v : freq) for (int q = 0; q < radix; q++) f.push_back(v + q * step);
            freq.swap(f); step *= radix; len = h;
        }
        tw_.resize(16 * (size_t)m_); at_.resize((size_t)n);
        for (int p = 0; p < m_; p++)
            for (int l = 0; l < 8; l++) {
                const double a = -2 * math::kPi * freq[p] * l / n;
                tw_[16 * (size_t)p + l] = (float)std::cos(a); tw_[16 * (size_t)p + 8 + l] = (float)std::sin(a);
                at_[(size_t)(freq[p] + m_ * l)] = (p & ~7) * 8 + 8 * l + (p & 7);
            }
    }
    // The powers of the n points re + j im (which are overwritten): bin k is pw[at(k)]
    void run(float* re, float* im, float* pw) const { lanes(re, im, m_, w_.data()); join(re, im, tw_.data(), pw, m_); }
    int at(int k) const { return at_[(size_t)k]; }
    // Only the lanes' transforms, in place, for who needs a few bins: bin k is the sum over the lanes l of row(k)[l] e^(-j 2 pi k l / n), row(k) the 8 values from there on
    void lanesOnly(float* re, float* im) const { lanes(re, im, m_, w_.data()); }
    size_t row(int k) const { const int a = at_[(size_t)(k % m_)]; return 8 * (size_t)((a >> 6) * 8 + (a & 7)); }
private:
    int m_ = 0;
    std::vector<float> w_, tw_;
    std::vector<int> at_;
};

} // namespace dect2::dtr
