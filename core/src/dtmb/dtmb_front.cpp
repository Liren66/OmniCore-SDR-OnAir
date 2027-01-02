// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTMB front end (see dtmb_front.h).
#include "dect2/dtmb/dtmb_front.h"
#include "dect2/dtmb/dtmb_defs.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include "dect2/dsp/simd.h"
#include "dect2/common/window.h"

namespace dect2::dtmb {

namespace {
constexpr int kSpan = 20;      // symbols on each side of the pulse
constexpr double kBeta = 5.0;  // Kaiser window of the truncated pulse
double besselI0(double x) { return dect2::window::besselI0(x, 50, 0.0); }

// Adds the sums of n samples (a few thousand: summed in single precision)
DECT2_SIMD_BODY void sumBlockBody(const float* x, size_t n, double& sr, double& si) {
    typedef float Vec4 __attribute__((vector_size(16)));
    Vec4 a[4] = {};
    size_t i = 0;
    for (; i + 8 <= n; i += 8)
        for (int k = 0; k < 4; k++) { Vec4 v; std::memcpy(&v, x + 2 * i + 4 * k, sizeof v); a[k] += v; }
    const Vec4 s = (a[0] + a[1]) + (a[2] + a[3]);
    float re = s[0] + s[2], im = s[1] + s[3];
    for (; i < n; i++) { re += x[2 * i]; im += x[2 * i + 1]; }
    sr += re; si += im;
}
DECT2_AVX2_DISPATCH(void, sumBlock, (const float* x, size_t n, double& sr, double& si), (x, n, sr, si))

}

bool SrrcResampler::configure(double inRate, double symRate) {
    if (inRate < symRate * 1.0516) return false;   // 7.95 Msps for the 8 MHz channel: the roll-off of 0.05 has to fit
    inRate_ = inRate;
    ratio_ = inRate / symRate;
    half_ = (int)std::ceil(kSpan * ratio_);
    taps_ = 2 * half_;
    lead_ = (int)std::ceil(3 * ratio_ * 1.001) + 2;       // see filterLoop: how far the first of four outputs lies before the last
    stride_ = (lead_ + taps_ + lead_ + 11) & ~7;
    bank_.assign((size_t)(phases_ + 1) * (size_t)stride_, 0.f);
    const double i0b = besselI0(kBeta);
    for (int p = 0; p <= phases_; p++) {
        const double f = (double)p / phases_;
        for (int k = 0; k < taps_; k++) {
            const double d = (double)(k - half_ + 1) - f;        // input samples from the output instant
            const double t = d / ratio_;                          // symbol periods
            const double u = t / kSpan;
            const double w = std::fabs(u) < 1.0 ? besselI0(kBeta * std::sqrt(1.0 - u * u)) / i0b : 0.0;
            bank_[(size_t)p * (size_t)stride_ + (size_t)(lead_ + k)] = (float)(srrcPulse(t) * w / ratio_);
        }
    }
    reset();
    return true;
}

void SrrcResampler::reset() {
    re_.assign((size_t)half_ + 2, 0.f);   // silence in front of the first sample
    im_.assign(re_.size(), 0.f);
    fill_ = re_.size();
    pos_ = (int64_t)std::llround((double)re_.size() * kOne);
    spacing_ = 0;
    step_ = (int64_t)std::llround(ratio_ * kOne);
    dc_re_ = dc_im_ = 0;
    dcCount_ = 0;
}

void SrrcResampler::push(const cf32* in, size_t n) {
    if (!n || taps_ == 0) return;
    // DC offset of the radio: a slow average (time constant 25 ms), a plain average at first so that it settles quickly; updated per block
    double sr = 0, si = 0;
    for (size_t i = 0; i < n; i += 4096) sumBlock(reinterpret_cast<const float*>(in + i), std::min<size_t>(4096, n - i), sr, si);
    const double alpha = std::max((double)n / (inRate_ * 0.025), (double)n / ((double)dcCount_ + (double)n));
    dc_re_ += std::min(1.0, alpha) * (sr / (double)n - dc_re_);
    dc_im_ += std::min(1.0, alpha) * (si / (double)n - dc_im_);
    dcCount_ += n;
    const float dr = dcOn_ ? (float)dc_re_ : 0.f, di = dcOn_ ? (float)dc_im_ : 0.f;
    if (fill_ + n + (size_t)stride_ + 32 > re_.size()) { re_.resize(fill_ + n + (size_t)stride_ + 32 + 65536); im_.resize(re_.size()); }
    float* r = &re_[fill_];
    float* m = &im_[fill_];
    for (size_t i = 0; i < n; i++) { r[i] = in[i].real() - dr; m[i] = in[i].imag() - di; }
    fill_ += n;
}

size_t SrrcResampler::available() const {
    // outputs with base + taps (in whole blocks of eight) <= fill
    const int64_t lastPos = (int64_t)(fill_ - (size_t)((taps_ + 7) & ~7) + (size_t)(half_ - 1)) * (int64_t)kOne;
    if (lastPos < pos_) return 0;
    return (size_t)((lastPos - pos_) / step_) + 1;
}

namespace {
typedef float Vec4 __attribute__((vector_size(16)));
template <class V> DECT2_SIMD_BODY void load(V& v, const float* p) { std::memcpy(&v, p, sizeof v); }   // (no Vec8f by value: g++ warns)
DECT2_SIMD_BODY Vec4 fold(Vec4 v) { return v; }
DECT2_SIMD_BODY Vec4 fold(const Vec8f& v) { return __builtin_shufflevector(v, v, 0, 1, 2, 3) + __builtin_shufflevector(v, v, 4, 5, 6, 7); }
// the sums of the lanes of two vectors, in halves: a, b, a, b
DECT2_SIMD_BODY Vec4 pairSums(Vec4 a, Vec4 b) { return __builtin_shufflevector(a, b, 0, 4, 1, 5) + __builtin_shufflevector(a, b, 2, 6, 3, 7); }
DECT2_SIMD_BODY Vec4 foursome(Vec4 p, Vec4 q) { return __builtin_shufflevector(p, q, 0, 1, 4, 5) + __builtin_shufflevector(p, q, 2, 3, 6, 7); }

// Two outputs over the same input samples: h[u] is moved so that its taps meet the samples of output u, with zeros around them. An input
// sample is read once for all outputs, which would otherwise be most of the work. n: a multiple of four.
template <class V>
DECT2_SIMD_BODY Vec4 twoOutputs(const float* re, const float* im, const float* const* h, int n) {
    constexpr int W = (int)(sizeof(V) / sizeof(float));
    V a0 = {}, a1 = {}, b0 = {}, b1 = {};
    int t = 0;
    for (; t + W <= n; t += W) {
        V r, i, h0, h1; load(r, re + t); load(i, im + t); load(h0, h[0] + t); load(h1, h[1] + t);
        a0 += r * h0; b0 += i * h0; a1 += r * h1; b1 += i * h1;
    }
    Vec4 c0 = fold(a0), c1 = fold(a1), d0 = fold(b0), d1 = fold(b1);
    if (t < n) {
        Vec4 r, i, h0, h1; load(r, re + t); load(i, im + t); load(h0, h[0] + t); load(h1, h[1] + t);
        c0 += r * h0; d0 += i * h0; c1 += r * h1; d1 += i * h1;
    }
    return foursome(pairSums(c0, d0), pairSums(c1, d1));
}

// Four at once (eight sums), where the processor has the registers for it
template <class V>
DECT2_SIMD_BODY void fourOutputs(const float* re, const float* im, const float* const* h, int n, float* o) {
    constexpr int W = (int)(sizeof(V) / sizeof(float));
    V a0 = {}, a1 = {}, a2 = {}, a3 = {}, b0 = {}, b1 = {}, b2 = {}, b3 = {};
    int t = 0;
    for (; t + W <= n; t += W) {
        V r, i; load(r, re + t); load(i, im + t);
        V h0; load(h0, h[0] + t); a0 += r * h0; b0 += i * h0;
        V h1; load(h1, h[1] + t); a1 += r * h1; b1 += i * h1;
        V h2; load(h2, h[2] + t); a2 += r * h2; b2 += i * h2;
        V h3; load(h3, h[3] + t); a3 += r * h3; b3 += i * h3;
    }
    Vec4 c0 = fold(a0), c1 = fold(a1), c2 = fold(a2), c3 = fold(a3), d0 = fold(b0), d1 = fold(b1), d2 = fold(b2), d3 = fold(b3);
    if (t < n) {
        Vec4 r, i; load(r, re + t); load(i, im + t);
        Vec4 h0, h1, h2, h3; load(h0, h[0] + t); load(h1, h[1] + t); load(h2, h[2] + t); load(h3, h[3] + t);
        c0 += r * h0; d0 += i * h0; c1 += r * h1; d1 += i * h1; c2 += r * h2; d2 += i * h2; c3 += r * h3; d3 += i * h3;
    }
    const Vec4 x = foursome(pairSums(c0, d0), pairSums(c1, d1)), y = foursome(pairSums(c2, d2), pairSums(c3, d3));
    std::memcpy(o, &x, sizeof x); std::memcpy(o + 4, &y, sizeof y);
}

struct Bank { const float* h; int stride, lead, taps, half; };

// Output `at` of the filter: its first input sample and its taps (the nearest of the 512 phases; a carry moves to the next input sample)
DECT2_SIMD_BODY long outputAt(const Bank& b, int64_t pos, const float*& h) {
    const int shift = 32 - 9;
    const int64_t p = pos + (1ll << (shift - 1));
    h = b.h + (size_t)((uint32_t)p >> shift) * (size_t)b.stride + b.lead;
    return (long)(p >> 32) - (b.half - 1);
}

template <class V, bool Four>
DECT2_SIMD_BODY void filterRun(const float* re, const float* im, const Bank& b, int64_t& pos, int64_t step, size_t n, float* o) {
    size_t k = 0;
    const float* h[4]; long base[4];
    if (Four) for (; k + 4 <= n; k += 4, pos += 4 * step) {
        for (int u = 0; u < 4; u++) base[u] = outputAt(b, pos + u * step, h[u]);
        for (int u = 1; u < 4; u++) h[u] -= base[u] - base[0];
        fourOutputs<V>(re + base[0], im + base[0], h, (b.taps + (int)(base[3] - base[0]) + 3) & ~3, o + 2 * k);
    }
    for (; k < n; k += 2) {
        const bool both = k + 1 < n;   // (a single last output is computed twice)
        for (int u = 0; u < 2; u++) base[u] = outputAt(b, both ? pos + u * step : pos, h[u]);
        h[1] -= base[1] - base[0];
        const Vec4 x = twoOutputs<V>(re + base[0], im + base[0], h, (b.taps + (int)(base[1] - base[0]) + 3) & ~3);
        std::memcpy(o + 2 * k, &x, both ? 16 : 8);
        pos += both ? 2 * step : step;
    }
}
#ifdef DECT2_X86_DISPATCH
DECT2_AVX2_TARGET void filterAvx2(const float* re, const float* im, const Bank& b, int64_t& pos, int64_t step, size_t n, float* o) {
    filterRun<Vec8f, true>(re, im, b, pos, step, n, o);
}
#endif
void filterLoop(const float* re, const float* im, const Bank& b, int64_t& pos, int64_t step, size_t n, float* o) {
#ifdef DECT2_X86_DISPATCH
    if (cpuHasAvx2()) { filterAvx2(re, im, b, pos, step, n, o); return; }
#endif
#ifdef __aarch64__
    filterRun<Vec4, true>(re, im, b, pos, step, n, o);
#else
    filterRun<Vec4, false>(re, im, b, pos, step, n, o);
#endif
}
}

size_t SrrcResampler::pull(std::vector<cf32>& out, size_t maxOut) {
    if (taps_ == 0) return 0;
    size_t n = std::min(available(), maxOut);
    const size_t at = out.size();
    out.resize(at + n);
    cf32* o = out.data() + at;
    filterLoop(re_.data(), im_.data(), Bank{bank_.data(), stride_, lead_, taps_, half_}, pos_, step_, n, reinterpret_cast<float*>(o));
    dropUsed();
    return n;
}

size_t SrrcResampler::skip(size_t maxOut) {
    if (taps_ == 0) return 0;
    const size_t n = std::min(available(), maxOut);
    pos_ += (int64_t)n * step_;
    dropUsed();
    return n;
}

// drops the input that is no longer needed
void SrrcResampler::dropUsed() {
    const long keepFrom = (long)(pos_ >> 32) - (half_ - 1) - 1 - kHistory;
    if (keepFrom > 16384) {
        const size_t d = (size_t)keepFrom;
        std::memmove(re_.data(), re_.data() + d, (fill_ - d) * sizeof(float));
        std::memmove(im_.data(), im_.data() + d, (fill_ - d) * sizeof(float));
        fill_ -= d;
        pos_ -= (int64_t)d << 32;
    }
}

} // namespace dect2::dtmb
