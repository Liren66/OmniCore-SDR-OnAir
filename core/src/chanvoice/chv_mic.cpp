// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The filter bank of the wireless microphone finder (see chv_mic.h).
#include "chv_mic.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/window.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace chv {

namespace {
using math::kPi;

// Four floats at a time: GCC does not vectorise these loops at -O2, and eight are slow outside AVX2
typedef float Vec4f __attribute__((vector_size(16)));
inline Vec4f load4(const float* p) { Vec4f v; std::memcpy(&v, p, sizeof v); return v; }
inline void store4(float* p, Vec4f v) { std::memcpy(p, &v, sizeof v); }

// n a multiple of 4
void split(const cf32* x, float* re, float* im, int n) {
    const float* p = reinterpret_cast<const float*>(x);
    for (int j = 0; j < n; j += 4) {
        const Vec4f a = load4(p + 2 * j), b = load4(p + 2 * j + 4);
        store4(re + j, __builtin_shufflevector(a, b, 0, 2, 4, 6)); store4(im + j, __builtin_shufflevector(a, b, 1, 3, 5, 7));
    }
}
void weigh(const float* xr, const float* xi, const float* h, float* re, float* im, int n) {
    int j = 0;
    for (; j + 4 <= n; j += 4) {
        const Vec4f w = load4(h + j);
        store4(re + j, load4(xr + j) * w); store4(im + j, load4(xi + j) * w);
    }
    for (; j < n; j++) { re[j] = xr[j] * h[j]; im[j] = xi[j] * h[j]; }
}
// out = (re + i im) (tr + i ti) (gr + i gi)
void turn(const float* re, const float* im, const float* tr, const float* ti, float gr, float gi, cf32* out, int n) {
    int l = 0;
    float* o = reinterpret_cast<float*>(out);
    for (; l + 4 <= n; l += 4) {
        const Vec4f a = load4(tr + l), b = load4(ti + l), yr = load4(re + l), yi = load4(im + l);
        const Vec4f zr = a * gr - b * gi, zi = a * gi + b * gr;
        const Vec4f pr = yr * zr - yi * zi, pi = yr * zi + yi * zr;
        store4(o + 2 * l, __builtin_shufflevector(pr, pi, 0, 4, 1, 5)); store4(o + 2 * l + 4, __builtin_shufflevector(pr, pi, 2, 6, 3, 7));
    }
    for (; l < n; l++) {
        const float zr = tr[l] * gr - ti[l] * gi, zi = tr[l] * gi + ti[l] * gr;
        out[l] = cf32(re[l] * zr - im[l] * zi, re[l] * zi + im[l] * zr);
    }
}
int log2of(int x) { int l = 0; while ((1 << l) < x) l++; return l; }
} // namespace

bool MicBank::configure(double inRate, double outRate, double occupiedHz) {
    stop();
    if (inRate == inRate_ && outRate == outRate_ && occupiedHz == occupied_) return usable_;
    usable_ = false; inRate_ = inRate; outRate_ = outRate; occupied_ = occupiedHz;
    // The low-pass before the small transform is flat to a little beyond the resampler's own half-way point and has ended (80 dB) at the edge
    // of the bins taken, so the shape of the channel is the resampler's: the one a microphone gets from a Channelizer.
    const double pass = 0.5 * outRate * 0.94, lowest = 290e3 / 192e3 * outRate;
    int dec = 1;
    while (inRate / (2 * dec) >= lowest) dec *= 2;
    if (dec < 4) return false;
    double err = 1;
    if (!proto_.configure(inRate / dec, outRate, &err, occupiedHz) || err > 1e-6) return false;
    dec_ = dec; midRate_ = inRate / dec;
    const double atten = 80, stopHz = 0.5 * midRate_;
    const int taps = (int)std::ceil((atten - 7.95) / (2.285 * 2 * kPi * (stopHz - pass) / inRate)) + 1;
    lap_ = (taps + 2 * dec - 1) / (2 * dec) * (2 * dec);
    m_ = 1024;
    while (m_ < 4 * lap_) m_ *= 2;   // longer ones save little, and at 20 Msps they outgrow the first cache
    hop_ = m_ - lap_; lm_ = log2of(m_); mc_ = m_ / dec; lc_ = log2of(mc_);
    // its response, no longer than the overlap: the segments join without a trace
    const double fc = 0.5 * (pass + stopHz) / inRate, beta = 0.1102 * (atten - 8.7), i0 = window::besselI0(beta);
    const int half = lap_ / 2;
    std::vector<double> h((size_t)half);
    double sum = 0;
    for (int k = 0; k < half; k++) {
        const double a = 2 * fc * k, r = (double)k / half;
        h[(size_t)k] = (k ? std::sin(kPi * a) / (kPi * a) : 1.0) * window::besselI0(beta * std::sqrt(1 - r * r)) / i0;
        sum += (k ? 2 : 1) * h[(size_t)k];
    }
    xr_.assign((size_t)m_, 0.f); xi_.assign((size_t)m_, 0.f);
    for (int k = 0; k < half; k++) { xr_[(size_t)k] = (float)(h[(size_t)k] / sum); if (k) xr_[(size_t)(m_ - k)] = xr_[(size_t)k]; }
    fftSplit(xr_.data(), xi_.data(), lm_, false);
    resp_.resize((size_t)mc_); re_.resize((size_t)mc_); im_.resize((size_t)mc_); mid_.resize((size_t)(hop_ / dec_));
    for (int j = 0; j < mc_; j++) resp_[(size_t)j] = xr_[(size_t)(j < mc_ / 2 ? j : j + m_ - mc_)] / (float)m_;
    return usable_ = true;
}

void MicBank::setShift(Tap& t, double hz) const {
    t.hz_ = hz;
    const double bin = inRate_ / m_;
    t.kc_ = (int64_t)std::llround(hz / bin);
    const double w = -2 * kPi * (hz - (double)t.kc_ * bin) / midRate_;
    const int cnt = hop_ / dec_;
    t.tr_.resize((size_t)cnt); t.ti_.resize((size_t)cnt);
    for (int l = 0; l < cnt; l++) { t.tr_[(size_t)l] = (float)std::cos(w * l); t.ti_[(size_t)l] = (float)std::sin(w * l); }
}

void MicBank::transform(const cf32* seg) {
    split(seg, xr_.data(), xi_.data(), m_);
    fftSplit(xr_.data(), xi_.data(), lm_, false);
}

void MicBank::take(Tap& t, std::vector<cf32>& out) {
    const int half = mc_ / 2;
    for (int j = -half; j < half;) {
        const int64_t k = ((t.kc_ + j) % m_ + m_) % m_;
        const int at = j < 0 ? j + mc_ : j;
        const int run = (int)std::min<int64_t>((j < 0 ? 0 : half) - j, m_ - k);   // up to where one of the two wraps
        weigh(xr_.data() + k, xi_.data() + k, resp_.data() + at, re_.data() + at, im_.data() + at, run);
        j += run;
    }
    fftSplit(re_.data(), im_.data(), lc_, true);
    // the bins were taken as if the mixer had stood at zero at the segment's first sample; the first output lies half an overlap later
    const int first = lap_ / 2, cnt = hop_ / dec_;
    const double a = 2 * kPi * ((double)((t.kc_ * first) % m_) / m_ - t.turns_);
    turn(re_.data() + first / dec_, im_.data() + first / dec_, t.tr_.data(), t.ti_.data(), (float)std::cos(a), (float)std::sin(a), mid_.data(), cnt);
    t.turns_ += t.hz_ * hop_ / inRate_;
    t.turns_ -= std::floor(t.turns_);
    t.rs_.process(mid_.data(), (size_t)cnt, out);
}

std::unique_ptr<MicBank::Tap> MicBank::open(double hz, const cf32* past, size_t n, std::vector<cf32>& out) {
    if (!usable_) return nullptr;
    auto t = std::make_unique<Tap>();
    t->rs_ = proto_;
    setShift(*t, hz);
    if (!running_) {
        const size_t have = std::min(n, (size_t)lap_);
        pend_.assign((size_t)lap_ - have, cf32(0, 0));
        pend_.insert(pend_.end(), past + (n - have), past + n);
        running_ = true;
    }
    if (n < pend_.size()) return t;
    // the segments before the next one, on the bank's own grid: the output runs on into what process() gives
    const int64_t next = (int64_t)(n - pend_.size());
    std::vector<cf32> seg((size_t)m_);
    for (int64_t s = next - (next + lap_ / 2) / hop_ * hop_; s < next; s += hop_) {
        const size_t lead = s < 0 ? (size_t)-s : 0;
        std::fill(seg.begin(), seg.begin() + (long)lead, cf32(0, 0));
        std::copy(past + (s + (int64_t)lead), past + (s + m_), seg.begin() + (long)lead);
        transform(seg.data());
        take(*t, out);
    }
    return t;
}

void MicBank::retune(double hz, const std::vector<Tap*>& taps) {
    if (!running_) return;
    // the samples waiting are turned as if the span had stood at the new centre already, with no step where the new ones follow
    const double w = -2 * kPi * hz / inRate_;
    const double end = (double)pend_.size();
    for (size_t i = 0; i < pend_.size(); i++) { const double a = w * ((double)i - end); pend_[i] *= cf32((float)std::cos(a), (float)std::sin(a)); }
    for (Tap* t : taps) {
        t->turns_ += hz * (end - lap_ / 2) / inRate_;
        t->turns_ -= std::floor(t->turns_);
        setShift(*t, t->hz_ - hz);
    }
}

void MicBank::process(const cf32* x, size_t n, const std::vector<Tap*>& taps, const std::vector<std::vector<cf32>*>& outs) {
    if (taps.empty() || !running_) { stop(); return; }
    pend_.insert(pend_.end(), x, x + n);
    size_t at = 0;
    for (; at + (size_t)m_ <= pend_.size(); at += (size_t)hop_) {
        transform(pend_.data() + at);
        for (size_t i = 0; i < taps.size(); i++) take(*taps[i], *outs[i]);
    }
    pend_.erase(pend_.begin(), pend_.begin() + (long)at);
}

} // namespace chv
} // namespace dect2
