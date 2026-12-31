// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTMB demodulator pieces (see dtmb_demod.h).
#include "dect2/dtmb/dtmb_demod.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include "dtmb_simd.h"

namespace dect2::dtmb {

// ---------------------------------------------------------------- channel estimate
namespace {
// sum over t < n of (re + j im)[t] * c[t]; re and im carry zeros up to the next multiple of 8, the chips may run on.
// Compiled twice on x86-64: the baseline path and one for AVX2 + FMA, picked at run time (dect2/dsp/simd.h). Only the ARM build has
// hand-written NEON in dotRI; on x86 the loop of the body vectorises itself under the AVX2 target, which the caller does not have.
DECT2_SIMD_BODY void correlateBody(const float* re, const float* im, const float* c, int n, float& sr, float& si) {
    dotRI(re, im, c, (n + 7) & ~7, sr, si);
}
DECT2_AVX2_DISPATCH(void, correlate, (const float* re, const float* im, const float* c, int n, float& sr, float& si), (re, im, c, n, sr, si))

// Body equaliser: the per-bin pass (a complex multiply with a reciprocal of the response magnitude). 4096 bins a frame, and
// this loop is the single hottest scalar loop of the multi-carrier path: compiled for baseline and AVX2 + FMA like the rest.
DECT2_SIMD_BODY void equalizeBinsBody(const cf32* y, const cf32* h, cf32* out, float* var, float noise, int n) {
    for (int k = 0; k < n; k++) {
        const float hr = h[(size_t)k].real(), hi = h[(size_t)k].imag();
        const float p = hr * hr + hi * hi;
        const float den = p > 1e-9f ? p : 1e-9f;
        const float inv = 1.f / den;
        const float yr = y[(size_t)k].real(), yi = y[(size_t)k].imag();
        out[(size_t)k] = cf32((yr * hr + yi * hi) * inv, (yi * hr - yr * hi) * inv);
        var[(size_t)k] = noise * inv;
    }
}
DECT2_AVX2_DISPATCH(void, equalizeBins, (const cf32* y, const cf32* h, cf32* out, float* var, float noise, int n), (y, h, out, var, noise, n))

// Single-carrier equaliser: the MMSE filter of one bin, y *= conj(h) / (|h|^2 + lambda), and the mean gain over the bins.
DECT2_SIMD_BODY void mmseBinsBody(cf32* y, const cf32* h, int n, float lambda, float& gSum) {
    float acc = 0.f;
    for (int k = 0; k < n; k++) {
        const float hr = h[(size_t)k].real(), hi = h[(size_t)k].imag();
        const float p = hr * hr + hi * hi;
        const float d = p + lambda;
        const float inv = 1.f / d;
        acc += p * inv;
        const float yr = y[(size_t)k].real(), yi = y[(size_t)k].imag();
        y[(size_t)k] = cf32((yr * hr + yi * hi) * inv, (yi * hr - yr * hi) * inv);
    }
    gSum = acc;
}
DECT2_AVX2_DISPATCH(void, mmseBins, (cf32* y, const cf32* h, int n, float lambda, float& gSum), (y, h, n, lambda, gSum))

// v *= s over n complex values (the FFT normalisation of the body)
DECT2_SIMD_BODY void scaleCf32Body(cf32* v, float s, int n) {
    for (int i = 0; i < n; i++) v[(size_t)i] *= s;
}
DECT2_AVX2_DISPATCH(void, scaleCf32, (cf32* v, float s, int n), (v, s, n))
} // namespace

HeaderEstimator::HeaderEstimator(Header h) : h_(h) {
    amp_ = std::sqrt(headerInfo(h).powerRatio / 2.0);
    setWindow(16, 64);
}

void HeaderEstimator::setWindow(int pre, int post) {
    const HeaderInfo& hi = headerInfo(h_);
    // the window must leave room for rows: a full period for the cyclic headers, a few hundred rows for PN595
    // (PN595: the fixed sequence must give clearly more rows than unknown taps)
    const int maxTotal = hi.cyclic() ? hi.prefix + hi.suffix : (hi.length + 1) * 10 / 26;
    pre = std::max(0, pre);
    post = std::max(1, post);
    if (pre + post > maxTotal) { const double f = (double)maxTotal / (pre + post); pre = (int)(pre * f); post = std::max(1, (int)(post * f)); }
    pre_ = pre; post_ = post;
    const int L = pre + post;
    if (hi.cyclic()) {
        rows_ = hi.core;
        const int lo = post - 1, hiT = hi.length - hi.core - pre;   // first row index range
        t0_ = (lo + hiT) / 2;
    } else {
        t0_ = post - 1;
        rows_ = hi.length - pre - t0_;
        const auto cached = minvCache_.find({pre_, post_});
        if (cached != minvCache_.end()) { minv_ = cached->second; return; }
        // normal matrix of the fixed sequence over these rows
        const auto& c = pnChips(h_);
        std::vector<double> a((size_t)L * (size_t)L, 0.0);
        for (int m = 0; m < L; m++) for (int k = m; k < L; k++) {
            double s = 0;
            for (int t = t0_; t < t0_ + rows_; t++) s += (double)c[(size_t)(t - (m - pre))] * (double)c[(size_t)(t - (k - pre))];
            a[(size_t)m * (size_t)L + (size_t)k] = a[(size_t)k * (size_t)L + (size_t)m] = s;
        }
        for (int i = 0; i < L; i++) a[(size_t)i * (size_t)L + (size_t)i] += 1e-3;   // tiny regularisation
        // invert by Gauss-Jordan (symmetric positive definite)
        minv_.assign((size_t)L * (size_t)L, 0.0);
        for (int i = 0; i < L; i++) minv_[(size_t)i * (size_t)L + (size_t)i] = 1.0;
        for (int col = 0; col < L; col++) {
            const double d = a[(size_t)col * (size_t)L + (size_t)col];
            for (int j = 0; j < L; j++) { a[(size_t)col * (size_t)L + (size_t)j] /= d; minv_[(size_t)col * (size_t)L + (size_t)j] /= d; }
            for (int r = 0; r < L; r++) {
                if (r == col) continue;
                const double f = a[(size_t)r * (size_t)L + (size_t)col];
                if (f == 0.0) continue;
                for (int j = 0; j < L; j++) { a[(size_t)r * (size_t)L + (size_t)j] -= f * a[(size_t)col * (size_t)L + (size_t)j]; minv_[(size_t)r * (size_t)L + (size_t)j] -= f * minv_[(size_t)col * (size_t)L + (size_t)j]; }
            }
        }
        if (minvCache_.size() >= 24) minvCache_.clear();
        minvCache_[{pre_, post_}] = minv_;
    }
}

void HeaderEstimator::estimate(const cf32* r, int phase, Taps& out) {
    const HeaderInfo& hi = headerInfo(h_);
    const int L = pre_ + post_;
    chipf_.assign((size_t)hi.length + 16, 0.f);
    {
        int8_t c[945];
        pnHeader(h_, phase, c);
        for (int i = 0; i < hi.length; i++) chipf_[(size_t)i] = (float)c[i];
    }
    // b[m] = sum_t r[t] chip[t - m] over the rows: the correlation of the received header with the PN
    std::vector<std::complex<double>> b((size_t)L);
    re_.resize((size_t)rows_ + 8); im_.resize((size_t)rows_ + 8);
    double energy = 0;
    for (int t = 0; t < rows_; t++) { re_[(size_t)t] = r[t0_ + t].real(); im_[(size_t)t] = r[t0_ + t].imag(); energy += (double)re_[(size_t)t] * re_[(size_t)t] + (double)im_[(size_t)t] * im_[(size_t)t]; }
    for (int t = rows_; t < rows_ + 8; t++) { re_[(size_t)t] = im_[(size_t)t] = 0.f; }
    for (int mi = 0; mi < L; mi++) {
        const int m = mi - pre_;
        float sr, si;
        correlate(re_.data(), im_.data(), &chipf_[(size_t)(t0_ - m)], rows_, sr, si);
        b[(size_t)mi] = std::complex<double>(sr, si);
    }
    std::vector<std::complex<double>> g((size_t)L);
    if (hi.cyclic()) {
        // normal matrix (P + 1) I - 1 1^T over a full period
        std::complex<double> sum = 0;
        for (auto& v : b) sum += v;
        const double P = hi.core;
        for (int i = 0; i < L; i++) g[(size_t)i] = (b[(size_t)i] + sum / (P + 1.0 - L)) / (P + 1.0);
    } else {
        for (int i = 0; i < L; i++) {
            std::complex<double> acc = 0;
            for (int j = 0; j < L; j++) acc += minv_[(size_t)i * (size_t)L + (size_t)j] * b[(size_t)j];
            g[(size_t)i] = acc;
        }
    }
    // residual energy of the fit
    double fit = 0;
    for (int i = 0; i < L; i++) fit += (std::conj(g[(size_t)i]) * b[(size_t)i]).real();
    const double resid = std::max(0.0, energy - fit);
    out.pre = pre_; out.post = post_;
    out.noise = (float)(resid / std::max(1, rows_ - L));
    out.tapVar = out.noise / (float)(rows_ * headerInfo(h_).powerRatio);
    out.v.resize((size_t)L);
    // r = sum g chip with g = h * amp (1 + j): divide the header symbol out
    const std::complex<double> inv = 1.0 / (amp_ * std::complex<double>(1.0, 1.0));
    for (int i = 0; i < L; i++) out.v[(size_t)i] = cf32(g[(size_t)i] * inv);
    // variance of a tap before the division is about noise / rows
    out.energy = 0; out.peakPower = 0; out.peakIndex = 0;
    for (int i = 0; i < L; i++) {
        const float p = std::norm(out.v[(size_t)i]);
        out.energy += p;
        if (p > out.peakPower) { out.peakPower = p; out.peakIndex = i - pre_; }
    }
}

void HeaderEstimator::clean(Taps& t, float sigmaTap, float threshold) {
    const float lim = threshold * sigmaTap;
    t.energy = 0; t.peakPower = 0; t.peakIndex = 0; t.peakFrac = 0;
    const int L = (int)t.v.size();
    for (int i = 0; i < L; i++) {
        float p = std::norm(t.v[(size_t)i]);
        if (p < lim) { t.v[(size_t)i] = cf32(0, 0); p = 0; }
        t.energy += p;
        if (p > t.peakPower) { t.peakPower = p; t.peakIndex = i - t.pre; }
    }
    // fractional position of the strongest tap by a parabola through its power and its neighbours
    const int ip = t.peakIndex + t.pre;
    if (t.peakPower > 0 && ip > 0 && ip + 1 < L) {
        const float a = std::sqrt(std::norm(t.v[(size_t)ip - 1])), b = std::sqrt(t.peakPower), c = std::sqrt(std::norm(t.v[(size_t)ip + 1]));
        const float den = a - 2 * b + c;
        if (std::fabs(den) > 1e-12f) t.peakFrac = std::max(-0.5f, std::min(0.5f, 0.5f * (a - c) / den));
    }
}

// ---------------------------------------------------------------- body
BodyEqualizer::BodyEqualizer() : fft_(kBody) {
    z_.resize((size_t)kBody + 2048);
    y_.resize((size_t)kBody);
    hh_.resize((size_t)kBody);
}

namespace {
constexpr int kMaxHeader = 945, kChipPad = 1024;   // zeros on both sides of the chips: no path reaches further than its window

struct Path { int lag; float re, im; };

// z[i] -= sum over the paths of (re + j im) chips[first + i - lag] for i < n, in blocks of eight that stay in registers. The products with a
// chip are exact, so that only the order of the paths decides about the rounding.
DECT2_SIMD_BODY void subtractPathsBody(float* z, int n, const Path* p, int np, const float* chips, int first) {
    typedef float V4 __attribute__((vector_size(16)));
    for (int i = 0; i < n; i += 8) {
        const int len = n - i < 8 ? n - i : 8;
        float re[8] = {}, im[8] = {};
        for (int k = 0; k < len; k++) { re[k] = z[2 * (i + k)]; im[k] = z[2 * (i + k) + 1]; }
        V4 r0, r1, i0, i1;
        std::memcpy(&r0, re, 16); std::memcpy(&r1, re + 4, 16); std::memcpy(&i0, im, 16); std::memcpy(&i1, im + 4, 16);
        const float* c = chips + first + i;
        for (int k = 0; k < np; k++) {
            V4 c0, c1;
            std::memcpy(&c0, c - p[k].lag, 16); std::memcpy(&c1, c - p[k].lag + 4, 16);
            r0 -= c0 * p[k].re; r1 -= c1 * p[k].re;
            i0 -= c0 * p[k].im; i1 -= c1 * p[k].im;
        }
        std::memcpy(re, &r0, 16); std::memcpy(re + 4, &r1, 16); std::memcpy(im, &i0, 16); std::memcpy(im + 4, &i1, 16);
        for (int k = 0; k < len; k++) { z[2 * (i + k)] = re[k]; z[2 * (i + k) + 1] = im[k]; }
    }
}
DECT2_AVX2_DISPATCH(void, subtractPaths, (float* z, int n, const Path* p, int np, const float* chips, int first), (z, n, p, np, chips, first))
} // namespace

// z[t' + pre] for t' = -pre .. N + post - 1: the received samples of the body (r points at t' = 0) with the leakage of the header before it and of
// the header after it taken out, using the channel estimates of those two headers: a path at lag m puts chip n at t' = n + m - Lh for the header
// before and at t' = N + n + m for the one after.
static void removeLeakage(const cf32* r, const Taps& ha, const int8_t* chipsA, const Taps& hb, const int8_t* chipsB, int Lh, double amp, int N, cf32* z) {
    const int pre = ha.pre, post = ha.post;
    std::copy(r - pre, r + N + post, z);
    const cf32 pa = cf32((float)amp, (float)amp);
    float chips[kMaxHeader + 2 * kChipPad];
    std::vector<Path> paths;
    // fromHeader: the first sample of the window, counted from the start of the header
    auto take = [&](const Taps& h, const int8_t* c, int fromHeader, cf32* out) {
        paths.clear();
        for (int i = 0; i < (int)h.v.size(); i++) {
            const cf32 g = h.v[(size_t)i];
            if (g == cf32(0, 0)) continue;
            const cf32 v = g * pa;
            paths.push_back({i - h.pre, v.real(), v.imag()});
        }
        std::fill(chips, chips + kChipPad, 0.f);
        for (int i = 0; i < Lh; i++) chips[kChipPad + i] = (float)c[i];
        std::fill(chips + kChipPad + Lh, chips + 2 * kChipPad + Lh, 0.f);
        subtractPaths(reinterpret_cast<float*>(out), pre + post, paths.data(), (int)paths.size(), chips, kChipPad + fromHeader);
    };
    take(ha, chipsA, Lh - pre, z);          // t' = -pre .. post - 1
    take(hb, chipsB, -pre, z + N);          // t' = N - pre .. N + post - 1
}

// Variance of the error that a channel change between the two headers puts on the body (see BodyEqualizer::run)
static float headerDifference(const Taps& ha, const Taps& hb) {
    float diff = 0.f;
    const int lo = -std::max(ha.pre, hb.pre), hi = std::max(ha.post, hb.post);
    for (int m = lo; m < hi; m++) diff += std::norm(ha.at(m) - hb.at(m));
    return diff;
}

void BodyEqualizer::run(const cf32* r, const Taps& ha, const int8_t* chipsA, const Taps& hb, const int8_t* chipsB, int Lh, double amp, cf32* bins, float* var) {
    const int N = kBody;
    const int pre = ha.pre, post = ha.post;
    // z[t'] = r - leakage of both headers, for t' = -pre .. N + post - 1 (stored at z[t' + pre])
    removeLeakage(r, ha, chipsA, hb, chipsB, Lh, amp, N, z_.data());
    // circular convolution: the tail beyond the body wraps to its start, the leakage before it to its end
    for (int t = 0; t < N; t++) y_[(size_t)t] = z_[(size_t)(t + pre)];
    for (int t = 0; t < post; t++) y_[(size_t)t] += z_[(size_t)(N + t + pre)];
    for (int t = N - pre; t < N; t++) y_[(size_t)t] += z_[(size_t)(t - N + pre)];
    const float norm = 1.f / std::sqrt((float)N);
    fft_.forward(y_.data());
    scaleCf32(y_.data(), norm, N);
    // frequency response: the mean of the two header estimates, unit gain for a single tap at lag 0
    std::fill(hh_.begin(), hh_.end(), cf32(0, 0));
    for (int mi = 0; mi < (int)ha.v.size(); mi++) { const int m = mi - ha.pre; hh_[(size_t)((m + N) % N)] += 0.5f * ha.v[(size_t)mi]; }
    for (int mi = 0; mi < (int)hb.v.size(); mi++) { const int m = mi - hb.pre; hh_[(size_t)((m + N) % N)] += 0.5f * hb.v[(size_t)mi]; }
    fft_.forward(hh_.data());
    // The body is equalised with the mean of the two responses; if the channel (or the level, or the carrier phase) moved between the headers, the
    // difference is an error of the carriers that no noise estimate sees. A body with a level step in the middle would otherwise come out as
    // confidently wrong symbols, and the symbol interleaver spreads those over about 170 frames of codewords. Half the difference is the worst
    // error, a quarter of its energy the variance of a linear change.
    const float diff = headerDifference(ha, hb);
    const float noise = 0.5f * (ha.noise + hb.noise) + 0.25f * diff;
    equalizeBins(y_.data(), hh_.data(), bins, var, noise, N);
}

// ---------------------------------------------------------------- single carrier body
SingleCarrierEqualizer::SingleCarrierEqualizer() : fft_(kFft) {
    z_.resize((size_t)kBody + 1024);
    y_.resize((size_t)kFft);
    hh_.resize((size_t)kFft);
}

// After the leakage of the headers is out, the samples of the body window are the plain (linear) convolution of the 3780 symbols with the channel,
// which is 3780 + pre + post - 1 long: it fits a 4096 point circular convolution without wrapping, so the channel can be undone in the frequency
// domain with the symbols zero padded. The filter is the minimum mean square error one; its output is scaled to unit gain.
void SingleCarrierEqualizer::run(const cf32* r, const Taps& ha, const int8_t* chipsA, const Taps& hb, const int8_t* chipsB, int Lh, double amp, cf32* sym, float* var) {
    const int N = kBody, P = kFft;
    const int pre = ha.pre, post = ha.post;
    removeLeakage(r, ha, chipsA, hb, chipsB, Lh, amp, N, z_.data());
    const int span = N + pre + post - 1;
    std::fill(y_.begin(), y_.end(), cf32(0, 0));
    for (int i = 0; i < span; i++) y_[(size_t)((i - pre + P) % P)] = z_[(size_t)i];   // sample t' sits at t' mod P
    fft_.forward(y_.data());
    std::fill(hh_.begin(), hh_.end(), cf32(0, 0));
    for (int mi = 0; mi < (int)ha.v.size(); mi++) { const int m = mi - ha.pre; hh_[(size_t)((m + P) % P)] += 0.5f * ha.v[(size_t)mi]; }
    for (int mi = 0; mi < (int)hb.v.size(); mi++) { const int m = mi - hb.pre; hh_[(size_t)((m + P) % P)] += 0.5f * hb.v[(size_t)mi]; }
    fft_.forward(hh_.data());
    // noise per sample (header fit, plus what a change of the channel between the headers does), per bin of the symbol energy: lambda
    const float noise = 0.5f * (ha.noise + hb.noise) + 0.25f * headerDifference(ha, hb);
    const float lambda = std::max(noise * (float)span / (float)N, 1e-9f);
    float gSum = 0;
    mmseBins(y_.data(), hh_.data(), P, lambda, gSum);
    const float g = std::max(1e-3f, (float)((double)gSum / P));
    fft_.inverse(y_.data());
    const float scale = 1.f / ((float)P * g);
    // unbiased output: the error is the MMSE (1 - g) in units of the biased output, so (1 - g) / g after scaling
    const float v = std::max(1e-9f, (1.f - g) / g);
    for (int t = 0; t < N; t++) { sym[t] = y_[(size_t)t] * scale; var[t] = v; }
}

// ---------------------------------------------------------------- system information
void siScores(const cf32* si, const float* w, float* scores) {
    float v[kSiSymbols], sw = 0;
    const float r2 = 1.f / std::sqrt(2.f);
    for (int s = 0; s < kSiSymbols; s++) { v[s] = (si[s].real() + si[s].imag()) * r2; sw += w[s]; }
    // the unit points are (+-1 +-j) / sqrt 2: the projection on (1 + j) / sqrt 2 is +-1
    uint8_t chips[kSiSymbols];
    for (int i = 3; i <= 24; i++) {
        siChips(i, chips);
        float acc = 0;
        for (int s = 0; s < kSiSymbols; s++) acc += w[s] * v[s] * (chips[s] ? 1.f : -1.f);
        scores[i - 3] = sw > 0 ? acc / sw : 0.f;
    }
}

} // namespace dect2::dtmb
