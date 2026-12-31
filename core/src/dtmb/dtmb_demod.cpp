// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTMB demodulator pieces (see dtmb_demod.h).
#include "dect2/dtmb/dtmb_demod.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include "dtmb_simd.h"

namespace dect2::dtmb {

constexpr int kMaxHeader = 945, kMaxWindow = 1024;   // a window: the lags of a channel estimate
constexpr int kChipPad = 1536;                       // zeros on both sides of the chips, for the paths that end inside the window

// ---------------------------------------------------------------- channel estimate
namespace {
// sum over t < n of (re + j im)[t] * c[t]; re and im carry zeros up to the next multiple of 8, the chips may run on.
// Compiled twice on x86-64: the baseline path and one for AVX2 + FMA, picked at run time (dect2/dsp/simd.h). Only the ARM build has
// hand-written NEON in dotRI; on x86 the loop of the body vectorises itself under the AVX2 target, which the caller does not have.
DECT2_SIMD_BODY void correlateBody(const float* re, const float* im, const float* c, int n, float& sr, float& si) {
    dotRI(re, im, c, (n + 7) & ~7, sr, si);
}
DECT2_AVX2_DISPATCH(void, correlate, (const float* re, const float* im, const float* c, int n, float& sr, float& si), (re, im, c, n, sr, si))

// Both equalisers work on blocks of 64 bins, split into real and imaginary parts: loops that every compiler turns into vectors
constexpr int kBlock = 64;
struct SplitBins { float yr[kBlock], yi[kBlock], hr[kBlock], hi[kBlock]; };
DECT2_SIMD_BODY void loadBins(const cf32* y, const cf32* h, int n, SplitBins& b) {
    const float* yf = reinterpret_cast<const float*>(y); const float* hf = reinterpret_cast<const float*>(h);
    for (int k = 0; k < n; k++) { b.yr[k] = yf[2 * k]; b.yi[k] = yf[2 * k + 1]; }
    for (int k = 0; k < n; k++) { b.hr[k] = hf[2 * k]; b.hi[k] = hf[2 * k + 1]; }
}

// Body equaliser: y * scale / h and the noise of each bin
DECT2_SIMD_BODY void equalizeBinsBody(const cf32* y, float scale, const cf32* h, cf32* out, float* var, float noise, int n) {
    SplitBins b;
    float re[kBlock], im[kBlock], v[kBlock];
    for (int at = 0; at < n; at += kBlock) {
        const int len = std::min(kBlock, n - at);
        loadBins(y + at, h + at, len, b);
        for (int k = 0; k < len; k++) {
            const float hr = b.hr[k], hi = b.hi[k];
            const float p = hr * hr + hi * hi;
            const float den = p > 1e-9f ? p : 1e-9f;
            const float inv = 1.f / den;
            const float yr = b.yr[k] * scale, yi = b.yi[k] * scale;
            re[k] = (yr * hr + yi * hi) * inv; im[k] = (yi * hr - yr * hi) * inv;
            v[k] = noise * inv;
        }
        std::memcpy(var + at, v, (size_t)len * sizeof(float));
        float* o = reinterpret_cast<float*>(out + at);
        for (int k = 0; k < len; k++) { o[2 * k] = re[k]; o[2 * k + 1] = im[k]; }
    }
}
DECT2_AVX2_DISPATCH(void, equalizeBins, (const cf32* y, float scale, const cf32* h, cf32* out, float* var, float noise, int n), (y, scale, h, out, var, noise, n))

// Single-carrier equaliser: the MMSE filter of one bin, y *= conj(h) / (|h|^2 + lambda), and the mean gain over the bins.
DECT2_SIMD_BODY void mmseBinsBody(cf32* y, const cf32* h, int n, float lambda, float& gSum) {
    SplitBins b;
    float re[kBlock], im[kBlock], g[kBlock], acc[8] = {};
    for (int at = 0; at < n; at += kBlock) {   // n is a multiple of the block
        loadBins(y + at, h + at, kBlock, b);
        for (int k = 0; k < kBlock; k++) {
            const float hr = b.hr[k], hi = b.hi[k];
            const float p = hr * hr + hi * hi;
            const float inv = 1.f / (p + lambda);
            g[k] = p * inv;
            re[k] = (b.yr[k] * hr + b.yi[k] * hi) * inv; im[k] = (b.yi[k] * hr - b.yr[k] * hi) * inv;
        }
        for (int k = 0; k < kBlock; k += 8) for (int j = 0; j < 8; j++) acc[j] += g[k + j];
        float* o = reinterpret_cast<float*>(y + at);
        for (int k = 0; k < kBlock; k++) { o[2 * k] = re[k]; o[2 * k + 1] = im[k]; }
    }
    gSum = ((acc[0] + acc[4]) + (acc[1] + acc[5])) + ((acc[2] + acc[6]) + (acc[3] + acc[7]));
}
DECT2_AVX2_DISPATCH(void, mmseBins, (cf32* y, const cf32* h, int n, float lambda, float& gSum), (y, h, n, lambda, gSum))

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
    start_.resize(kMaxWindow); end_.resize(kMaxWindow);
    y_.resize((size_t)kBody);
    hh_.resize((size_t)kBody);
}

namespace {
struct Path { int lag; float re, im; };

// z[i] -= sum over the paths of (re + j im) chips[first + i - lag] for i < n (at most kMaxWindow), sixteen samples at a time that stay in
// registers. The products with a chip are exact, so that only the order of the paths decides about the rounding.
DECT2_SIMD_BODY void subtractPathsBody(cf32* z, int n, const Path* p, int np, const float* chips, int first) {
    typedef float V4 __attribute__((vector_size(16)));
    float re[kMaxWindow + 16], im[kMaxWindow + 16];
    for (int i = 0; i < n; i++) { re[i] = z[i].real(); im[i] = z[i].imag(); }
    for (int i = n; i < n + 16; i++) re[i] = im[i] = 0.f;
    for (int i = 0; i < n; i += 16) {
        V4 a[4], b[4];
        std::memcpy(a, re + i, sizeof a); std::memcpy(b, im + i, sizeof b);
        for (int k = 0; k < np; k++) {
            V4 c[4];
            std::memcpy(c, chips + first + i - p[k].lag, sizeof c);
            const float gr = p[k].re, gi = p[k].im;
            a[0] -= c[0] * gr; a[1] -= c[1] * gr; a[2] -= c[2] * gr; a[3] -= c[3] * gr;
            b[0] -= c[0] * gi; b[1] -= c[1] * gi; b[2] -= c[2] * gi; b[3] -= c[3] * gi;
        }
        std::memcpy(re + i, a, sizeof a); std::memcpy(im + i, b, sizeof b);
    }
    for (int i = 0; i < n; i++) z[i] = cf32(re[i], im[i]);
}
DECT2_AVX2_DISPATCH(void, subtractPaths, (cf32* z, int n, const Path* p, int np, const float* chips, int first), (z, n, p, np, chips, first))
} // namespace

// The two ends of the body, where the headers reach in: `start` gets the samples t' = -pre .. post - 1 and `end` t' = N - pre .. N + post - 1 (r points at
// t' = 0), with the leakage of the header before and after taken out, using the channel estimates of those two headers: a path at lag m puts
// chip n at t' = n + m - Lh for the header before and at t' = N + n + m for the one after.
static void removeLeakage(const cf32* r, const Taps& ha, const int8_t* chipsA, const Taps& hb, const int8_t* chipsB, int Lh, double amp, int N, cf32* start, cf32* end) {
    const int pre = ha.pre, post = ha.post;
    const cf32 pa = cf32((float)amp, (float)amp);
    float chips[kMaxHeader + 2 * kChipPad] = {};
    std::vector<Path> paths;
    // from: the first sample of the window, counted from the start of the header
    auto take = [&](const Taps& h, const int8_t* c, int from, const cf32* in, cf32* out) {
        std::copy(in, in + pre + post, out);
        paths.clear();
        for (int i = 0; i < (int)h.v.size(); i++) {
            const cf32 g = h.v[(size_t)i];
            if (g == cf32(0, 0)) continue;
            const cf32 v = g * pa;
            paths.push_back({i - h.pre, v.real(), v.imag()});
        }
        for (int i = 0; i < Lh; i++) chips[kChipPad + i] = (float)c[i];
        subtractPaths(out, pre + post, paths.data(), (int)paths.size(), chips, kChipPad + from);
    };
    take(ha, chipsA, Lh - pre, r - pre, start);
    take(hb, chipsB, -pre, r + N - pre, end);
}

// The mean of two channel estimates as an impulse response of length n (lags below 0 at its end), transformed
static void meanResponse(const Taps& ha, const Taps& hb, MixedFft& fft, std::vector<cf32>& h) {
    const int n = (int)h.size(), pre = std::max(ha.pre, hb.pre), post = std::max(ha.post, hb.post);
    std::fill(h.begin(), h.begin() + post, cf32(0, 0));
    std::fill(h.end() - pre, h.end(), cf32(0, 0));
    for (const Taps* t : {&ha, &hb})
        for (int i = 0; i < (int)t->v.size(); i++) { const int m = i - t->pre; h[(size_t)(m < 0 ? m + n : m)] += 0.5f * t->v[(size_t)i]; }
    fft.forwardEnds(h.data(), post, pre);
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
    // circular convolution: the tail beyond the body wraps to its start, the leakage before it to its end
    removeLeakage(r, ha, chipsA, hb, chipsB, Lh, amp, N, start_.data(), end_.data());
    std::copy(r + post, r + N - pre, y_.begin() + post);
    for (int t = 0; t < post; t++) y_[(size_t)t] = start_[(size_t)(t + pre)] + end_[(size_t)(t + pre)];
    for (int t = 0; t < pre; t++) y_[(size_t)(N - pre + t)] = end_[(size_t)t] + start_[(size_t)t];
    fft_.forward(y_.data());
    // frequency response: the mean of the two header estimates, unit gain for a single tap at lag 0
    meanResponse(ha, hb, fft_, hh_);
    // The body is equalised with the mean of the two responses; if the channel (or the level, or the carrier phase) moved between the headers, the
    // difference is an error of the carriers that no noise estimate sees. A body with a level step in the middle would otherwise come out as
    // confidently wrong symbols, and the symbol interleaver spreads those over about 170 frames of codewords. Half the difference is the worst
    // error, a quarter of its energy the variance of a linear change.
    const float diff = headerDifference(ha, hb);
    const float noise = 0.5f * (ha.noise + hb.noise) + 0.25f * diff;
    equalizeBins(y_.data(), 1.f / std::sqrt((float)N), hh_.data(), bins, var, noise, N);
}

// ---------------------------------------------------------------- single carrier body
SingleCarrierEqualizer::SingleCarrierEqualizer() : fft_(kFft) {
    start_.resize(kMaxWindow); end_.resize(kMaxWindow);
    y_.resize((size_t)kFft);
    hh_.resize((size_t)kFft);
}

// After the leakage of the headers is out, the samples of the body window are the plain (linear) convolution of the 3780 symbols with the channel,
// which is 3780 + pre + post - 1 long: it fits a 4096 point circular convolution without wrapping, so the channel can be undone in the frequency
// domain with the symbols zero padded. The filter is the minimum mean square error one; its output is scaled to unit gain.
void SingleCarrierEqualizer::run(const cf32* r, const Taps& ha, const int8_t* chipsA, const Taps& hb, const int8_t* chipsB, int Lh, double amp, cf32* sym, float* var) {
    const int N = kBody, P = kFft;
    const int pre = ha.pre, post = ha.post;
    const int span = N + pre + post - 1;
    // Sample t' sits at t' mod P. Written in the order of time: a window longer than the P - N spare values meets itself, and there the later sample stays
    removeLeakage(r, ha, chipsA, hb, chipsB, Lh, amp, N, start_.data(), end_.data());
    std::fill(y_.begin() + N, y_.end(), cf32(0, 0));
    std::copy(start_.begin(), start_.begin() + pre, y_.end() - pre);
    std::copy(start_.begin() + pre, start_.begin() + pre + post, y_.begin());
    std::copy(r + post, r + N - pre, y_.begin() + post);
    for (int i = 0; i < pre + post - 1; i++) y_[(size_t)((N - pre + i) % P)] = end_[(size_t)i];
    fft_.forward(y_.data());
    meanResponse(ha, hb, fft_, hh_);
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
    for (int t = 0; t < N; t++) sym[t] = y_[(size_t)t] * scale;
    std::fill(var, var + N, v);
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
