// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "marine_bank.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/window.h"
#include "dect2/dsp/fir_dot.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace marine {

namespace {
using dect2::math::kPi;
constexpr double kGroupWidthHz = 40000.0;     // channels this close share the first stage
constexpr double kStageRate = 160000.0;       // the lowest rate after it
constexpr int kTaps = 64, kPhases = 64;

// low-pass with cut-off fc (cycles per sample), t samples from the middle
double lowpassAt(double t, double fc, double halfLen, double beta) {
    const double r = t / halfLen;
    if (std::fabs(r) >= 1.0) return 0.0;
    const double x = 2 * kPi * fc * t;
    return 2 * fc * (std::fabs(x) < 1e-9 ? 1.0 : std::sin(x) / x) * window::besselI0(beta * std::sqrt(1.0 - r * r), 40, 1e-12) / window::besselI0(beta, 40, 1e-12);
}
double wrap(double p) { return std::remainder(p, 2 * kPi); }
} // namespace

void DscBank::clear() { channels_.clear(); groups_.clear(); hist_.clear(); }

void DscBank::configure(double rate, double centreHz, const std::vector<double>& want, double dialHz, CallCb cb) {
    clear();
    cb_ = std::move(cb);
    std::vector<double> hz = want;
    std::sort(hz.begin(), hz.end());
    hz.erase(std::unique(hz.begin(), hz.end()), hz.end());
    if (hz.empty() || rate <= 0) return;
    dec_ = std::max(1, (int)std::floor(rate / kStageRate));
    len_ = 2 * ((5 * dec_ + 1) / 2);                     // flat over a group, about 58 dB down where its aliases would come from
    rate2_ = rate / dec_;
    for (size_t i = 0; i < hz.size();) {
        size_t j = i + 1;
        while (j < hz.size() && hz[j] - hz[i] <= kGroupWidthHz) j++;
        Group g;
        g.first = i; g.last = j;
        const double mid = 0.5 * (hz[i] + hz[j - 1]);
        g.w = 2 * kPi * (mid - centreHz) / rate;
        if (dec_ > 1) {
            const int m = len_ / 2;
            std::vector<double> h((size_t)m);
            double sum = 0;
            for (int k = 0; k < m; k++) { h[(size_t)k] = lowpassAt(k - (len_ - 1) * 0.5, 0.5 / dec_, len_ * 0.5 + 0.5, 5.4); sum += 2 * h[(size_t)k]; }
            std::vector<float> a((size_t)m), b((size_t)m);
            for (int k = 0; k < m; k++) {
                const double t = g.w * (k - (len_ - 1) * 0.5);
                a[(size_t)k] = (float)(h[(size_t)k] / sum * std::cos(t));
                b[(size_t)k] = (float)(h[(size_t)k] / sum * std::sin(t));
            }
            g.a = firDoubleTaps(a.data(), m); g.b = firDoubleTaps(b.data(), m);
            g.phase = wrap(-g.w * (len_ - 1) * 0.5);
        }
        for (size_t k = i; k < j; k++) {
            auto c = std::make_unique<Channel>();
            c->hz = hz[k];
            c->step = -2 * kPi * (hz[k] - mid) / rate2_;
            // half way to the nearest neighbour, so that a channel does not take the call of the next one for its own
            double nn = std::fabs(hz[k] - dialHz);
            if (k > 0) nn = std::min(nn, hz[k] - hz[k - 1]);
            if (k + 1 < hz.size()) nn = std::min(nn, hz[k + 1] - hz[k]);
            c->searchHz = std::clamp(nn * 0.5, 150.0, 600.0);
            c->buf.assign(kTaps, cf32(0, 0));
            c->pos = 0;
            Channel* raw = c.get();
            for (auto& d : c->dec) d.setCallback([this, raw](const DscCall& call) { if (cb_) cb_(*raw, call); });
            channels_.push_back(std::move(c));
        }
        groups_.push_back(std::move(g));
        i = j;
    }
    if (dec_ > 1) { sum_.assign((size_t)len_ / 2, cf32()); dif_.assign((size_t)len_ / 2, cf32()); }
    // 3.5 kHz pass band (the noise is measured over +-3 kHz), nothing folds into it from above 20.5 kHz
    table_.assign((size_t)(kPhases + 1) * 2 * kTaps, 0.f);
    const double fc = 12000.0 / rate2_;
    for (int p = 0; p <= kPhases; p++) {
        float h[kTaps];
        double sum = 0;
        for (int k = 0; k < kTaps; k++) { h[k] = (float)lowpassAt(k - (kTaps / 2 - 1) - (double)p / kPhases, fc, kTaps / 2, 7.0); sum += h[k]; }
        float* d = &table_[(size_t)p * 2 * kTaps];
        for (int k = 0; k < kTaps; k++) d[2 * k] = d[2 * k + 1] = (float)(h[k] / sum);
    }
}

void DscBank::stage1(const cf32* x, size_t n) {
    if (dec_ <= 1) {
        for (auto& g : groups_) {
            g.out.resize(n);
            cf32 rot((float)std::cos(g.phase), (float)-std::sin(g.phase));
            const cf32 st((float)std::cos(g.w), (float)-std::sin(g.w));
            for (size_t i = 0; i < n; i++) {
                const float xr = x[i].real(), xi = x[i].imag(), rr = rot.real(), ri = rot.imag();
                g.out[i] = cf32(xr * rr - xi * ri, xr * ri + xi * rr);
                rot = cf32(rr * st.real() - ri * st.imag(), rr * st.imag() + ri * st.real());
            }
            g.phase = wrap(g.phase + g.w * (double)n);
        }
        return;
    }
    for (auto& g : groups_) g.out.clear();
    hist_.insert(hist_.end(), x, x + n);
    const int m = len_ / 2;
    size_t pos = 0;
    for (; pos + (size_t)len_ <= hist_.size(); pos += (size_t)dec_) {
        // the two halves of the window added and subtracted, once for all groups
        const float* lo = reinterpret_cast<const float*>(hist_.data() + pos);
        const float* hi = reinterpret_cast<const float*>(hist_.data() + pos + (size_t)len_ - 1);
        float* s = reinterpret_cast<float*>(sum_.data());
        float* d = reinterpret_cast<float*>(dif_.data());
        for (int k = 0; k < m; k++) {
            const float ar = lo[2 * k], ai = lo[2 * k + 1], br = hi[-2 * k], bi = hi[-2 * k + 1];
            s[2 * k] = ar + br; s[2 * k + 1] = ai + bi; d[2 * k] = ar - br; d[2 * k + 1] = ai - bi;
        }
        for (auto& g : groups_) {
            const cf32 p = firDot(g.a.data(), sum_.data(), m), q = firDot(g.b.data(), dif_.data(), m);
            const float yr = p.real() + q.imag(), yi = p.imag() - q.real();     // p - j q
            const float rr = (float)std::cos(g.phase), ri = (float)-std::sin(g.phase);
            g.out.push_back(cf32(yr * rr - yi * ri, yr * ri + yi * rr));
            g.phase = wrap(g.phase + g.w * dec_);
        }
    }
    hist_.erase(hist_.begin(), hist_.begin() + (long)std::min(pos, hist_.size()));
}

void DscBank::stage2(Channel& c, const std::vector<cf32>& in) {
    mixed_.resize(in.size());
    cf32 rot((float)std::cos(c.phase), (float)std::sin(c.phase));
    const float sr = (float)std::cos(c.step), si = (float)std::sin(c.step);
    for (size_t i = 0; i < in.size(); i++) {
        const float xr = in[i].real(), xi = in[i].imag(), rr = rot.real(), ri = rot.imag();
        mixed_[i] = cf32(xr * rr - xi * ri, xr * ri + xi * rr);
        rot = cf32(rr * sr - ri * si, rr * si + ri * sr);
    }
    c.phase = wrap(c.phase + c.step * (double)in.size());
    c.buf.insert(c.buf.end(), mixed_.begin(), mixed_.end());
    base_.clear();
    const double step = rate2_ / kBaseRate;
    while ((size_t)c.pos + kTaps < c.buf.size()) {
        const size_t i0 = (size_t)c.pos;
        const double ph = (c.pos - (double)i0) * kPhases;
        const int p0 = (int)ph;
        const float a = (float)(ph - p0);
        const cf32 y0 = firDot(&table_[(size_t)p0 * 2 * kTaps], &c.buf[i0], kTaps);
        const cf32 y1 = firDot(&table_[(size_t)(p0 + 1) * 2 * kTaps], &c.buf[i0], kTaps);
        base_.push_back(cf32(y0.real() + a * (y1.real() - y0.real()), y0.imag() + a * (y1.imag() - y0.imag())));
        c.pos += step;
    }
    const size_t used = std::min((size_t)c.pos, c.buf.size());
    c.buf.erase(c.buf.begin(), c.buf.begin() + (long)used);
    c.pos -= (double)used;
}

void DscBank::feed(const cf32* x, size_t n) {
    if (channels_.empty()) return;
    constexpr size_t kChunk = 32768;
    for (size_t off = 0; off < n; off += kChunk) {
        stage1(x + off, std::min(kChunk, n - off));
        for (const auto& g : groups_) {
            if (g.out.empty()) continue;
            for (size_t k = g.first; k < g.last; k++) {
                Channel& c = *channels_[k];
                stage2(c, g.out);
                if (base_.empty()) continue;
                if (c.spec.push(base_.data(), base_.size())) {
                    c.info = c.spec.findFsk(170.0, c.searchHz);
                    if (c.info.found) c.fsk.setCentreHz(c.info.centreHz);
                    c.peakDb = std::max((float)c.info.levelDb, c.peakDb - 2.f);
                }
                c.fsk.process(base_.data(), base_.size(), [&](float v) { c.dec[0].pushBit(-v); c.dec[1].pushBit(-v); });   // M.493: the higher tone is B = 0
            }
        }
    }
}

} // namespace marine
} // namespace dect2
