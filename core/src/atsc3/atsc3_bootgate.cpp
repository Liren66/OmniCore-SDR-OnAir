// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "atsc3_bootgate.h"
#include "dect2/atsc3/atsc3_bootstrap.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stage_prof.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace atsc3 {

namespace {

constexpr int kCell = 16;             // kept samples per cell
constexpr double kPassHz = 1.9e6;     // the filter's edge: inside the bootstrap's band (2.25 MHz to each side), clear of the neighbour channel
// Noise alone gives a mean square of 1 / (kept samples in four repeated parts), about 1 / 1000, and passes this once in about e^17 tries. The full
// search needs the signal at about -3 dB, where a bootstrap gives 0.4 here (0.17 when squared).
constexpr float kLeast = 0.13f * 0.13f;

typedef float V4 __attribute__((vector_size(16)));
DECT2_SIMD_BODY V4 load4(const float* p) { V4 v; std::memcpy(&v, p, 16); return v; }

// Keeps every dec-th sample behind the filter (taps: a multiple of four; hr, hi hold every value twice). hi == nullptr: a real filter.
// The turning of the samples that a moved filter leaves out is a constant phase between a sample and its repetition, and of no interest here.
DECT2_SIMD_BODY void keepBody(const float* x, size_t count, int dec, const float* hr, const float* hi, int taps, float* re, float* im) {
    for (size_t k = 0; k < count; k++) {
        const float* p = x + 2 * k * (size_t)dec;
        V4 a = {0, 0, 0, 0}, b = a, c = a, d = a;
        for (int t = 0; t < 2 * taps; t += 8) {
            const V4 u = load4(p + t), v = load4(p + t + 4);
            a += u * load4(hr + t); b += v * load4(hr + t + 4);
            if (hi) { c += u * load4(hi + t); d += v * load4(hi + t + 4); }
        }
        a += b;
        float r = a[0] + a[2], i = a[1] + a[3];
        if (hi) { c += d; r -= c[1] + c[3]; i += c[0] + c[2]; }
        re[k] = r; im[k] = i;
    }
}
DECT2_AVX2_DISPATCH(void, keep, (const float* x, size_t count, int dec, const float* hr, const float* hi, int taps, float* re, float* im), (x, count, dec, hr, hi, taps, re, im))

// The running sums over cells of the product with the repetition `lag` samples later (conjugated) and of the two energies: four values per cell.
DECT2_SIMD_BODY void sumsBody(const float* re, const float* im, int lag, size_t cells, double* s) {
    double r = 0, i = 0, e = 0, f = 0;
    s[0] = s[1] = s[2] = s[3] = 0;
    for (size_t c = 0; c < cells; c++) {
        const float* a = re + c * kCell;
        const float* b = im + c * kCell;
        V4 pr = {0, 0, 0, 0}, pi = pr, e1 = pr, e2 = pr;
        for (int k = 0; k < kCell; k += 4) {
            const V4 ar = load4(a + k), ai = load4(b + k), br = load4(a + lag + k), bi = load4(b + lag + k);
            pr += ar * br + ai * bi; pi += ai * br - ar * bi;
            e1 += ar * ar + ai * ai; e2 += br * br + bi * bi;
        }
        r += (double)((pr[0] + pr[1]) + (pr[2] + pr[3])); i += (double)((pi[0] + pi[1]) + (pi[2] + pi[3]));
        e += (double)((e1[0] + e1[1]) + (e1[2] + e1[3])); f += (double)((e2[0] + e2[1]) + (e2[2] + e2[3]));
        double* o = s + 4 * (c + 1);
        o[0] = r; o[1] = i; o[2] = e; o[3] = f;
    }
}
DECT2_AVX2_DISPATCH(void, sums, (const float* re, const float* im, int lag, size_t cells, double* s), (re, im, lag, cells, s))

} // namespace

BootstrapGate::BootstrapGate(double rate) : rate_(rate) {
    // about 3 Msamples/s are kept, with the repetition as close to a whole number of them as it gets
    const double lag = kBootstrapFft * rate / kBootstrapRate;
    double best = 1e9;
    for (int d = std::max(1, (int)std::ceil(rate / 3.4e6)); d <= std::max(1, (int)std::floor(rate / 2.6e6)); d++) {
        const double err = std::fabs(lag / d - std::round(lag / d));
        if (err < best) { best = err; dec_ = d; }
    }
    if (best > 1.0) dec_ = std::max(1, (int)std::lround(rate / 3e6));
    lag_ = (int)std::lround(lag / dec_);
    const double cell = kBootstrapRate / (rate / dec_) * kCell;   // samples of the bootstrap per cell
    win_ = std::max(1, (int)std::floor(520.0 / cell));
    for (int s = 0; s < 4; s++) off_[s] = (int)std::lround((s * kBootstrapSymbolLen + (s ? 504 : 0)) / cell);
    reach_ = (int)std::ceil(4 * kBootstrapSymbolLen / cell);
    const int taps = (6 * dec_ + 3) & ~3;
    lowpass_.resize((size_t)taps);
    const double fc = std::min(0.5, kPassHz / rate);
    double sum = 0;
    for (int t = 0; t < taps; t++) {
        const double u = t - 0.5 * (taps - 1), w = 0.54 + 0.46 * std::cos(2 * dect2::math::kPi * u / taps), a = 2 * dect2::math::kPi * fc * u;
        lowpass_[(size_t)t] = (float)(w * (u == 0 ? 1.0 : std::sin(a) / a));
        sum += lowpass_[(size_t)t];
    }
    for (float& h : lowpass_) h = (float)(h / sum);
}

void BootstrapGate::look(const cf32* x, size_t n, double centreHz) {
    seen_.clear();
    measure(x, n, centreHz);
}

void BootstrapGate::lookAlso(const cf32* x, size_t n, double centreHz) { measure(x, n, centreHz); }

void BootstrapGate::measure(const cf32* x, size_t n, double centreHz) {
    DECT2_STAGE("a3.gate");
    const int taps = (int)lowpass_.size();
    if (n < (size_t)taps) return;
    const size_t count = (n - (size_t)taps) / (size_t)dec_ + 1;
    if (count < (size_t)lag_ + kCell) return;
    const size_t cells = (count - (size_t)lag_) / kCell;
    if (cells < (size_t)(off_[3] + win_)) return;
    tapRe_.resize((size_t)taps * 2); tapIm_.resize((size_t)taps * 2);
    for (int t = 0; t < taps; t++) {
        const double a = -2 * dect2::math::kPi * centreHz / rate_ * t;
        tapRe_[(size_t)(2 * t)] = tapRe_[(size_t)(2 * t + 1)] = lowpass_[(size_t)t] * (float)std::cos(a);
        tapIm_[(size_t)(2 * t)] = tapIm_[(size_t)(2 * t + 1)] = lowpass_[(size_t)t] * (float)std::sin(a);
    }
    re_.resize(count); im_.resize(count);
    keep(reinterpret_cast<const float*>(x), count, dec_, tapRe_.data(), centreHz != 0 ? tapIm_.data() : nullptr, taps, re_.data(), im_.data());
    sum_.resize(4 * (cells + 1));
    sums(re_.data(), im_.data(), lag_, cells, sum_.data());

    // Each window is measured by its own energy, so an impulse spoils the windows it lies in and no others.
    const size_t wins = cells - (size_t)win_ + 1;
    zr_.resize(wins); zi_.resize(wins);
    double mr = 0, mi = 0;
    size_t alive = 0;
    for (size_t c = 0; c < wins; c++) {
        const double* a = &sum_[4 * c];
        const double* b = a + 4 * win_;
        const double e = (b[2] - a[2]) * (b[3] - a[3]);
        float r = 0, i = 0;
        if (e > 0) {   // not in a gap of zeros, and not where a value that is no number went by
            const double g = 1.0 / std::sqrt(e);
            r = (float)((b[0] - a[0]) * g); i = (float)((b[1] - a[1]) * g);
            mr += r; mi += i;
            alive++;
        }
        zr_[c] = r; zi_[c] = i;
    }
    // a steady carrier repeats everywhere: only what stands out of the look's mean counts
    const float br = alive ? (float)(mr / (double)alive) : 0.f, bi = alive ? (float)(mi / (double)alive) : 0.f;
    const size_t starts = wins - (size_t)off_[3];
    if (seen_.size() < starts) seen_.resize(starts, 0.f);
    const float *r0 = &zr_[0], *r1 = &zr_[(size_t)off_[1]], *r2 = &zr_[(size_t)off_[2]], *r3 = &zr_[(size_t)off_[3]];
    const float *i0 = &zi_[0], *i1 = &zi_[(size_t)off_[1]], *i2 = &zi_[(size_t)off_[2]], *i3 = &zi_[(size_t)off_[3]];
    float* o = seen_.data();
    for (size_t c = 0; c < starts; c++) {
        const float r = 0.25f * ((r0[c] + r1[c]) + (r2[c] + r3[c])) - br, i = 0.25f * ((i0[c] + i1[c]) + (i2[c] + i3[c])) - bi;
        const float v = r * r + i * i;
        o[c] = v > o[c] ? v : o[c];
    }
}

long BootstrapGate::next(size_t from) const {
    const size_t step = (size_t)dec_ * kCell;
    for (size_t c = (from + step - 1) / step; c < seen_.size(); c++) {
        if (!(seen_[c] > kLeast)) continue;
        // the symbols also fit two by two one symbol too early: the place is the best one within a bootstrap's length
        const size_t e = std::min(seen_.size(), c + (size_t)reach_);
        const size_t m = (size_t)(std::max_element(seen_.begin() + (std::ptrdiff_t)c, seen_.begin() + (std::ptrdiff_t)e) - seen_.begin());
        return (long)(m * step + lowpass_.size() / 2);
    }
    return -1;
}

} // namespace atsc3
} // namespace dect2
