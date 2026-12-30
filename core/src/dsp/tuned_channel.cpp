// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/tuned_channel.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kBeta = 8.4;           // Kaiser: 85 dB
constexpr double kTapsPerEdge = 5.45;   // taps = this * rate / transition
constexpr int kNoise = 1 << 14;

double bessel0(double x) {
    double s = 1, t = 1;
    for (int k = 1; k < 60; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; if (t < 1e-14 * s) break; }
    return s;
}

// Unit-power complex noise, one table for the program: a block takes a piece of it from a changing place
struct NoiseTable {
    std::vector<float> re, im;
    NoiseTable() : re(kNoise), im(kNoise) {
        uint64_t s = 0x9E3779B97F4A7C15ull;
        auto u = [&] { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return ((double)(s >> 11) + 0.5) / 9007199254740992.0; };
        for (int i = 0; i < kNoise; i++) {
            const double r = std::sqrt(-std::log(u())), a = 2 * kPi * u();
            re[(size_t)i] = (float)(r * std::cos(a)); im[(size_t)i] = (float)(r * std::sin(a));
        }
    }
};
const NoiseTable& noise() { static const NoiseTable t; return t; }

void split(const cf32* x, float* re, float* im, int n) {
    const float* p = reinterpret_cast<const float*>(x);
    for (int i = 0; i < n; i++) { re[i] = p[2 * i]; im[i] = p[2 * i + 1]; }
}
void join(const float* re, const float* im, cf32* x, int n) {
    float* p = reinterpret_cast<float*>(x);
    for (int i = 0; i < n; i++) { p[2 * i] = re[i]; p[2 * i + 1] = im[i]; }
}
void scaled(const float* a, float g, float* y, size_t n) { for (size_t i = 0; i < n; i++) y[i] = a[i] * g; }
int log2Up(double v) { int l = 0; while ((double)(1 << l) < v && l < 30) l++; return l; }
} // namespace

void BandKeeper::configure(double rate, double lo, double hi, double trans, int log2n, int taps) {
    log2n_ = log2n; n_ = 1 << log2n; taps_ = taps; hop_ = n_ - (n_ >> 3);   // taps_ - 1 <= n_ / 8
    in_.reset(); ownFloor_ = true;
    const size_t N = (size_t)n_;
    re_.assign(N, 0); im_.assign(N, 0); fRe_.assign(N, 0); fIm_.assign(N, 0);
    // the ideal band-pass, its edges in the middle of the transitions, under a Kaiser window
    const double a = (lo - trans / 2) / rate, b = (hi + trans / 2) / rate, mid = (taps - 1) / 2.0, i0 = bessel0(kBeta);
    for (int i = 0; i < taps; i++) {
        const double t = i - mid, r = mid > 0 ? t / mid : 0, w = bessel0(kBeta * std::sqrt(std::max(0.0, 1 - r * r))) / i0;
        const double g = (std::fabs(t) < 1e-9 ? b - a : std::sin(kPi * (b - a) * t) / (kPi * t)) * w, ph = kPi * (a + b) * t;
        re_[(size_t)i] = (float)(g * std::cos(ph)); im_[(size_t)i] = (float)(g * std::sin(ph));
    }
    fftSplit(re_.data(), im_.data(), log2n_, false);
    lo_ = (int)std::floor((lo - 1.2 * trans) / rate * n_);
    hi_ = (int)std::ceil((hi + 1.2 * trans) / rate * n_);
    if (hi_ - lo_ >= n_) { lo_ = -n_ / 2; hi_ = n_ / 2 - 1; }
    hRe_.resize((size_t)(hi_ - lo_ + 1)); hIm_.resize(hRe_.size());
    fill_.resize(hRe_.size());
    for (int k = lo_; k <= hi_; k++) {
        const size_t q = (size_t)(k & (n_ - 1)), j = (size_t)(k - lo_);
        hRe_[j] = re_[q] / (float)n_; hIm_[j] = im_[q] / (float)n_;   // the inverse transform is not normalised
        fill_[j] = (float)std::sqrt(std::max(0.0, 1.0 - (double)re_[q] * re_[q] - (double)im_[q] * im_[q]));
    }
    every_ = (int)std::clamp(0.05 * rate / hop_, 1.0, 64.0);
    reset();
}

void BandKeeper::inner(std::unique_ptr<BandKeeper> f, int log2k, int centreBin) {
    f->ownFloor_ = false;   // the slow band's own edges are filtered off: the capture's figure holds
    in_ = std::move(f); log2k_ = log2k; k_ = 1 << log2k; k0_ = centreBin;   // a multiple of 8: a hop is 7/8 of a transform, so the mixing phase is the same in every block
    kRe_.assign((size_t)k_, 0); kIm_.assign((size_t)k_, 0);
    // the band goes through this response twice, down and up: the noise fills what is left of both
    for (int k = lo_; k <= hi_; k++) {
        const size_t j = (size_t)(k - lo_);
        const double p = ((double)hRe_[j] * hRe_[j] + (double)hIm_[j] * hIm_[j]) * n_ * (double)n_;
        fill_[j] = (float)std::sqrt(std::max(0.0, 1 - p * p));
    }
    reset();
}

void BandKeeper::reset() {
    re_.assign((size_t)n_, 0); im_.assign((size_t)n_, 0); tailRe_.assign((size_t)(n_ - hop_), 0); tailIm_ = tailRe_; have_ = (size_t)(n_ - hop_);
    floor_ = 0; wait_ = 0; warm_ = 2; rnd_ = 0x2545F491u;
    if (in_) {
        in_->reset();
        low_.assign((size_t)k_, cf32(0, 0));
        lowOut_.assign((size_t)in_->hop_, cf32(0, 0)); lowPos_ = 0;   // the inner filter gives whole blocks: this much ahead, there is always one
    }
}

double BandKeeper::delaySamples() const {
    const double own = (taps_ - 1) / 2.0;
    if (!in_) return own;
    return 2 * own + (double)(n_ >> log2k_) * (in_->delaySamples() + in_->hop_);
}

// The noise a transform bin holds: the lower quarter of the averages over 8 bins of a windowed transform (a strong signal's skirts stay out of it)
void BandKeeper::measureFloor() {
    const double w0 = 2 * kPi / n_;
    double c = 1, s = 0; const double cs = std::cos(w0), sn = std::sin(w0);
    for (int i = 0; i < n_; i++) {   // Blackman
        const float w = (float)(0.42 - 0.5 * c + 0.08 * (2 * c * c - 1));
        fRe_[(size_t)i] = re_[(size_t)i] * w; fIm_[(size_t)i] = im_[(size_t)i] * w;
        const double t = c * cs - s * sn; s = s * cs + c * sn; c = t;
    }
    fftSplit(fRe_.data(), fIm_.data(), log2n_, false);
    const int g = n_ / 8;
    for (int i = 0; i < g; i++) {
        float p = 0;
        for (int k = 8 * i; k < 8 * i + 8; k++) p += fRe_[(size_t)k] * fRe_[(size_t)k] + fIm_[(size_t)k] * fIm_[(size_t)k];
        fRe_[(size_t)i] = p;
    }
    std::nth_element(fRe_.begin(), fRe_.begin() + g / 4, fRe_.begin() + g);
    const double f = fRe_[(size_t)(g / 4)] / 8 / 0.3046 / 0.70;   // the window's power, and the quarter point of such an average against its mean
    floor_ = floor_ > 0 && f > 0.5 * floor_ ? floor_ + 0.3 * (f - floor_) : f;   // a fall (a signal's click is over, less gain) at once
}

void BandKeeper::block(std::vector<cf32>& out) {
    if (ownFloor_ && wait_-- <= 0) { measureFloor(); wait_ = warm_ > 0 ? 0 : every_ - 1; if (warm_ > 0) warm_--; }
    const std::ptrdiff_t ovl = n_ - hop_;
    std::copy(re_.end() - ovl, re_.end(), tailRe_.begin()); std::copy(im_.end() - ovl, im_.end(), tailIm_.begin());
    fftSplit(re_.data(), im_.data(), log2n_, false);
    // the channel's bins aside, noise in all the others, the channel back on top
    const size_t m = hRe_.size();
    const size_t first = (size_t)(lo_ & (n_ - 1)), m1 = std::min(m, (size_t)n_ - first);   // the bins wrap at the end of the transform
    const auto take = [&](size_t from, size_t to, size_t bin) {
        for (size_t j = from; j < to; j++, bin++) {
            const float a = re_[bin], b = im_[bin];
            fRe_[j] = a * hRe_[j] - b * hIm_[j]; fIm_[j] = a * hIm_[j] + b * hRe_[j];
        }
    };
    take(0, m1, first);
    take(m1, m, 0);
    if (in_) {
        in_->floor_ = floor_ / n_ * k_ / n_ * in_->n_;   // the same noise per hertz at the slow rate
        const float up = (float)n_;   // the slow band: the same samples, one in n_ / k_
        std::fill(kRe_.begin(), kRe_.end(), 0.f); std::fill(kIm_.begin(), kIm_.end(), 0.f);
        for (size_t j = 0; j < m; j++) { const size_t q = (size_t)((lo_ + (int)j - k0_) & (k_ - 1)); kRe_[q] = fRe_[j]; kIm_[q] = fIm_[j]; }
        fftSplit(kRe_.data(), kIm_.data(), log2k_, true);
        const int ov = k_ >> 3, h = k_ - ov;
        lowBuf_.resize((size_t)h);
        join(kRe_.data() + ov, kIm_.data() + ov, lowBuf_.data(), h);
        in_->process(lowBuf_.data(), (size_t)h, lowOut_);
        std::copy(low_.end() - ov, low_.end(), low_.begin());
        std::copy(lowOut_.begin() + (std::ptrdiff_t)lowPos_, lowOut_.begin() + (std::ptrdiff_t)lowPos_ + h, low_.begin() + ov);
        lowPos_ += (size_t)h;
        if (lowPos_ > lowOut_.size() / 2) { lowOut_.erase(lowOut_.begin(), lowOut_.begin() + (std::ptrdiff_t)lowPos_); lowPos_ = 0; }
        split(low_.data(), kRe_.data(), kIm_.data(), k_);
        fftSplit(kRe_.data(), kIm_.data(), log2k_, false);
        const float g = up / (float)k_;
        for (size_t j = 0; j < m; j++) {
            const size_t q = (size_t)((lo_ + (int)j - k0_) & (k_ - 1));
            const float a = kRe_[q] * g, b = kIm_[q] * g;
            fRe_[j] = a * hRe_[j] - b * hIm_[j]; fIm_[j] = a * hIm_[j] + b * hRe_[j];
        }
    }
    rnd_ ^= rnd_ << 13; rnd_ ^= rnd_ >> 17; rnd_ ^= rnd_ << 5;
    const NoiseTable& t = noise();
    const float lvl = (float)(std::sqrt(std::max(0.0, floor_)) / n_);
    size_t at = rnd_ & (kNoise - 1);
    for (size_t k = 0; k < (size_t)n_;) {
        const size_t c = std::min((size_t)n_ - k, (size_t)kNoise - at);
        scaled(t.re.data() + at, lvl, re_.data() + k, c); scaled(t.im.data() + at, lvl, im_.data() + k, c);
        k += c; at = 0;
    }
    const auto put = [&](size_t from, size_t to, size_t bin) {
        for (size_t j = from; j < to; j++, bin++) { re_[bin] = re_[bin] * fill_[j] + fRe_[j]; im_[bin] = im_[bin] * fill_[j] + fIm_[j]; }
    };
    put(0, m1, first);
    put(m1, m, 0);
    fftSplit(re_.data(), im_.data(), log2n_, true);
    const size_t o = out.size();
    out.resize(o + (size_t)hop_);
    join(re_.data() + (n_ - hop_), im_.data() + (n_ - hop_), out.data() + o, hop_);
    std::copy(tailRe_.begin(), tailRe_.end(), re_.begin()); std::copy(tailIm_.begin(), tailIm_.end(), im_.begin());
    have_ = (size_t)ovl;
}

void BandKeeper::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    while (n) {
        const size_t c = std::min(n, (size_t)n_ - have_);
        split(x, re_.data() + have_, im_.data() + have_, (int)c);
        have_ += c; x += c; n -= c;
        if (have_ == (size_t)n_) block(out);
    }
}

void TunedChannel::configure(double rate, double lo, double hi, double trans) {
    if (rate == rate_ && lo == lo_ && hi == hi_ && trans == want_) return;
    rate_ = rate; lo_ = lo; hi_ = hi; want_ = trans;
    const double ny = rate / 2;
    all_ = !(rate > 0) || !(hi > lo) || (lo <= -ny && hi >= ny) || lo >= ny || hi <= -ny;
    if (all_) return;
    trans_ = trans = std::clamp(trans, rate * 1e-4, rate / 8);
    // An edge at the end of the capture has nothing beyond it, and the response would come in again at the other end
    if (lo - trans < -ny) lo = -ny + trans / 2;
    if (hi + trans > ny) hi = ny - trans / 2;
    const auto tapsFor = [](double r, double t) { return 2 * (int)std::ceil(kTapsPerEdge * r / t / 2 - 1e-6) + 1; };
    constexpr int kBig = 12;   // 4096 points: the fastest size per sample, everything in the first cache
    if (const double best = kTapsPerEdge * rate / (1 << (kBig - 3)); rate > 5e5 && trans < best && trans > 0.7 * best) trans_ = trans = best;   // nearly there: not worth a slower size
    const int taps = tapsFor(rate, trans), l = std::max(10, log2Up(8.0 * (taps - 1)));
    if (l > kBig && rate > 5e5) {
        const int n = 1 << kBig, tc = n / 8 + 1;
        const double bin = rate / n, coarse = kTapsPerEdge * rate / (tc - 1);
        const int k0 = 8 * (int)std::lround((lo + hi) / 2 / bin / 8);
        const double half = (hi - lo) / 2 + trans + 4 * bin;   // the coarse filter leaves the fine one's transition alone
        const int lk = std::max(8, log2Up(2 * (half + 1.2 * coarse) / bin + 2));
        if (lk <= kBig - 1) {
            const double c = k0 * bin, low = rate * (double)(1 << lk) / n;
            const int t2 = tapsFor(low, trans);
            auto f = std::make_unique<BandKeeper>();
            f->configure(low, lo - c, hi - c, trans, std::max(10, log2Up(8.0 * (t2 - 1))), t2);
            f_.configure(rate, c - half, c + half, coarse, kBig, tc);
            f_.inner(std::move(f), lk, k0);
            return;
        }
    }
    const int lg = std::min(l, 16), t1 = std::min(taps, (1 << lg) / 8 + 1);
    if (t1 < taps) trans_ = kTapsPerEdge * rate / (t1 - 1);   // the stop band begins further out, the channel stays whole
    f_.configure(rate, lo, hi, trans_, lg, t1);
}

void TunedChannel::reset() { if (!all_) f_.reset(); }

void TunedChannel::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    if (all_) { out.insert(out.end(), x, x + n); return; }
    f_.process(x, n, out);
}

} // namespace dect2
