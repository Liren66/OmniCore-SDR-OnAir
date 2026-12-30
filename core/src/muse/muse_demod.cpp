// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/muse/muse_dsp.h"
#include "dect2/muse/muse_proto.h"
#include "muse_simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRoll = 0.1;

constexpr float kMaxIn = 1e6f;   // a component beyond this (or not a number) is not a signal: the sample counts as zero

// Interleaved samples to two planes, turned by the mixer table when there is one
DECT2_SIMD_BODY void splitBody(const float* x, const float* wr, const float* wi, int n, float* re, float* im) {
    for (int k = 0; k < n; k += 8) {
        float a[8], b[8];
        for (int j = 0; j < 8; j++) { a[j] = x[2 * (k + j)]; b[j] = x[2 * (k + j) + 1]; }
        Vec8f u, v, au, av;
        load8(u, a); load8(v, b);
        abs8(au, u); abs8(av, v);
        const Vec8i good = (Vec8i)(au <= kMaxIn) & (Vec8i)(av <= kMaxIn);
        u = (Vec8f)((Vec8i)u & good); v = (Vec8f)((Vec8i)v & good);
        if (wr) {
            Vec8f c, s;
            load8(c, wr + k); load8(s, wi + k);
            const Vec8f t = u * c - v * s;
            v = u * s + v * c;
            u = t;
        }
        store8(re + k, u); store8(im + k, v);
    }
}
DECT2_AVX2_DISPATCH(void, split, (const float* x, const float* wr, const float* wi, int n, float* re, float* im), (x, wr, wi, n, re, im))

// Symmetric filter: out[i] = h[0] x[i + kSide] + sum of h[k] (x[i + kSide - k] + x[i + kSide + k])
DECT2_SIMD_BODY void bandFilterBody(const float* h, const float* x, int n, float* out) {
    x += FmDemod::kSide;
    for (int i = 0; i < n; i += 16) {
        Vec8f a, b, u, v, p, q;
        load8(u, x + i); load8(v, x + i + 8);
        a = h[0] * u; b = h[0] * v;
        for (int k = 1; k <= FmDemod::kSide; k++) {
            load8(u, x + i - k); load8(p, x + i + k);
            load8(v, x + i + 8 - k); load8(q, x + i + 8 + k);
            a += h[k] * (u + p); b += h[k] * (v + q);
        }
        store8(out + i, a); store8(out + i + 8, b);
    }
}
DECT2_AVX2_DISPATCH(void, bandFilter, (const float* h, const float* x, int n, float* out), (h, x, n, out))

// The turn from sample i - 1 to sample i, times scale, plus base. Arctangent from an odd polynomial, good to about 1e-5 rad.
DECT2_SIMD_BODY void turnsBody(const float* re, const float* im, float scale, float base, int n, float* out) {
    for (int i = 0; i < n; i += 8) {
        Vec8f a, b, c, d, ax, ay, lo, hi, t;
        load8(a, re + i); load8(b, im + i); load8(c, re + i - 1); load8(d, im + i - 1);
        const Vec8f x = a * c + b * d, y = b * c - a * d;
        abs8(ax, x); abs8(ay, y);
        const Vec8i steep = (Vec8i)(ay > ax);
        pick8(lo, steep, ax, ay); pick8(hi, steep, ay, ax);
        const Vec8f r = lo / (hi + 1e-30f), s = r * r;
        t = r * (0.99997726f + s * (-0.33262347f + s * (0.19354346f + s * (-0.11643287f + s * (0.05265332f - s * 0.01172120f)))));
        pick8(t, steep, 1.57079632679f - t, t);
        pick8(t, (Vec8i)(x < 0.0f), 3.14159265359f - t, t);
        sign8(t, t, y);
        store8(out + i, t * scale + base);
    }
}
DECT2_AVX2_DISPATCH(void, turns, (const float* re, const float* im, float scale, float base, int n, float* out), (re, im, scale, base, n, out))

// Dot products of n rows of the bank with the samples; four at a time, their sums are added side by side
DECT2_SIMD_BODY void strobesBody(const float* bank, int taps, const float* x, int64_t at, int64_t step, int n, float* out) {
    constexpr int kFrac = 24;   // 2^32 steps a sample, 2^8 rows
    typedef float V4f __attribute__((vector_size(16)));
    at += (int64_t)1 << (kFrac - 1);
    x -= taps / 2 - 1;
    for (int i = 0; i < n; i += 4) {
        const int m = n - i < 4 ? n - i : 4;
        V4f sum[4] = {};
        for (int k = 0; k < m; k++, at += step) {
            const int64_t q = at >> kFrac;
            const float* h = bank + (size_t)(q & (RxBank::kPhases - 1)) * (size_t)taps;
            const float* s = x + (q >> 8);
            Vec8f a = {}, b = {}, u, v, p, w;
            int j = 0;
            for (; j + 16 <= taps; j += 16) {
                load8(u, h + j); load8(v, h + j + 8); load8(p, s + j); load8(w, s + j + 8);
                a += u * p; b += v * w;
            }
            if (j < taps) { load8(u, h + j); load8(p, s + j); a += u * p; }
            a += b;
            V4f half[2];
            std::memcpy(half, &a, sizeof half);
            sum[k] = half[0] + half[1];
        }
#if defined(__x86_64__)
        __m128 r0, r1, r2, r3;
        std::memcpy(&r0, &sum[0], 16); std::memcpy(&r1, &sum[1], 16); std::memcpy(&r2, &sum[2], 16); std::memcpy(&r3, &sum[3], 16);
        _MM_TRANSPOSE4_PS(r0, r1, r2, r3);
        const __m128 r = _mm_add_ps(_mm_add_ps(r0, r1), _mm_add_ps(r2, r3));
#elif defined(__aarch64__)
        const float32x4_t r = vpaddq_f32(vpaddq_f32((float32x4_t)sum[0], (float32x4_t)sum[1]), vpaddq_f32((float32x4_t)sum[2], (float32x4_t)sum[3]));
#else
        float r[4];
        for (int k = 0; k < 4; k++) r[k] = (sum[k][0] + sum[k][1]) + (sum[k][2] + sum[k][3]);
#endif
        std::memcpy(out + i, &r, (size_t)m * sizeof(float));
    }
}
DECT2_AVX2_DISPATCH(void, strobes, (const float* bank, int taps, const float* x, int64_t at, int64_t step, int n, float* out),
                    (bank, taps, x, at, step, n, out))

} // namespace

double rrcPulse(double t) {
    const double b = kRoll;
    if (std::fabs(t) < 1e-9) return 1 - b + 4 * b / kPi;
    if (std::fabs(std::fabs(t) - 1 / (4 * b)) < 1e-9)
        return b / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * b)) + (1 - 2 / kPi) * std::cos(kPi / (4 * b)));
    return (std::sin(kPi * t * (1 - b)) + 4 * b * t * std::cos(kPi * t * (1 + b))) / (kPi * t * (1 - 16 * b * b * t * t));
}

void FmDemod::configure(double sampleRate, double deviationHz, double offsetHz) {
    fs_ = sampleRate;
    perHz_ = 112.0 / deviationHz;
    scale_ = (float)(perHz_ * fs_ / (2 * kPi));

    // band filter: Hamming windowed sinc
    const double fc = std::min(12e6, 0.45 * fs_) / fs_;
    double lp[kSide + 1], sum = 0;
    for (int m = 0; m <= kSide; m++) {
        const double s = m ? std::sin(2 * kPi * fc * m) / (kPi * m) : 2 * fc;
        lp[m] = s * (0.54 + 0.46 * std::cos(kPi * m / kSide));
        sum += m ? 2 * lp[m] : lp[m];
    }
    for (int m = 0; m <= kSide; m++) taps_[m] = (float)(lp[m] / sum);
    setOffset(offsetHz);
    restart();
}

// The mixer turns a whole number of times in a block, so that one table serves every block. What is left of the offset (at most half of
// fs / kFrontBlock) is a constant in the demodulated signal and is taken off there.
void FmDemod::setOffset(double hz) {
    if (!std::isfinite(hz)) hz = 0;
    const double turnsPerBlock = std::round(hz / fs_ * kFrontBlock);
    mix_ = turnsPerBlock != 0;
    base_ = (float)((turnsPerBlock * fs_ / kFrontBlock - hz) * perHz_);
    if (!mix_) return;
    wr_.resize(kFrontBlock);
    wi_.resize(kFrontBlock);
    const double turn = std::remainder(turnsPerBlock, (double)kFrontBlock);
    for (int k = 0; k < kFrontBlock; k++) {
        const double a = -2 * kPi * std::remainder(turn * k, (double)kFrontBlock) / kFrontBlock;
        wr_[(size_t)k] = (float)std::cos(a);
        wi_[(size_t)k] = (float)std::sin(a);
    }
}

void FmDemod::restart() {
    i_.assign(2 * kSide + kFrontBlock, 0.0f);
    q_ = i_;
    fi_.assign(1 + kFrontBlock, 0.0f);
    fq_ = fi_;
}

void FmDemod::run(const cf32* x, int from, int n, float* out) {
    split(reinterpret_cast<const float*>(x), mix_ ? wr_.data() + from : nullptr, mix_ ? wi_.data() + from : nullptr, n, i_.data() + 2 * kSide + from,
          q_.data() + 2 * kSide + from);
    bandFilter(taps_, i_.data() + from, n, fi_.data() + 1 + from);
    bandFilter(taps_, q_.data() + from, n, fq_.data() + 1 + from);
    turns(fi_.data() + 1 + from, fq_.data() + 1 + from, scale_, base_, n, out);
    if (from + n < kFrontBlock) return;
    fi_[0] = fi_[kFrontBlock];
    fq_[0] = fq_[kFrontBlock];
    std::memcpy(i_.data(), i_.data() + kFrontBlock, 2 * kSide * sizeof(float));
    std::memcpy(q_.data(), q_.data() + kFrontBlock, 2 * kSide * sizeof(float));
}

void RxBank::design(double sampleRate) {
    if (sampleRate == fs_) return;
    fs_ = sampleRate;
    const double half = std::ceil(16 * fs_ / kSymRate);
    taps_ = ((int)(2 * half) + 7) / 8 * 8;
    h_.assign((size_t)kPhases * (size_t)taps_, 0.0f);

    // the wanted response, and from it the impulse response at any time u (samples)
    const double f1 = (1 - kRoll) * kSymRate / 2, f2 = (1 + kRoll) * kSymRate / 2;
    constexpr int kSteps = 800;
    const double df = f2 / kSteps;
    std::vector<double> want(kSteps);
    for (int j = 0; j < kSteps; j++) {
        const double f = (j + 0.5) * df, x = kPi * f / fs_;
        want[(size_t)j] = (f <= f1 ? 1.0 : std::cos(kPi / (2 * kRoll * kSymRate) * (f - f1))) * x / std::sin(x);
    }
    auto pulse = [&](double u) {
        if (std::fabs(u) >= half + 1) return 0.0;
        // cos((j + 1/2) a) by its recurrence
        const double a = 2 * kPi * df * u / fs_, twice = 2 * std::cos(a);
        double now = std::cos(a / 2), before = now, acc = 0;
        for (int j = 0; j < kSteps; j++) {
            acc += want[(size_t)j] * now;
            const double next = twice * now - before;
            before = now;
            now = next;
        }
        return acc * std::sqrt(0.5 + 0.5 * std::cos(kPi * u / (half + 1)));
    };
    // It is smooth: worked out 32 times a symbol, a cubic between those points is good to 1e-6 of the peak
    const double each = fs_ / kSymRate / 32;
    std::vector<double> coarse((size_t)((taps_ / 2 + 1) / each) + 4);
    for (size_t i = 0; i < coarse.size(); i++) coarse[i] = pulse(((double)i - 1) * each);
    auto between = [&](double u) {
        const double at = std::fabs(u) / each;
        const size_t i = (size_t)at;
        const double t = at - (double)i, *c = &coarse[i];   // c[1] lies at i
        return c[1] + t * (c[2] - c[0] / 3 - c[1] / 2 - c[3] / 6 + t * ((c[0] + c[2]) / 2 - c[1] + t * ((c[3] - c[0]) / 6 + (c[1] - c[2]) / 2)));
    };
    std::vector<double> row((size_t)taps_);
    for (int p = 0; p < kPhases; p++) {
        double sum = 0;
        for (int k = 0; k < taps_; k++) sum += row[(size_t)k] = between(k - taps_ / 2 + 1 - (double)p / kPhases);
        for (int k = 0; k < taps_; k++) h_[(size_t)p * (size_t)taps_ + (size_t)k] = (float)(row[(size_t)k] / sum);
    }
}

void RxBank::run(const float* x, int64_t at, int64_t step, int n, float* out) const { strobes(h_.data(), taps_, x, at, step, n, out); }

} // namespace dect2::muse
