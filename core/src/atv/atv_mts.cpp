// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Stereo inside the FM sound carrier of the 525-line systems: see atv_mts.h.
#include "dect2/atv/atv_mts.h"
#include "dect2/atv/atv_btsc.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2 {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kFh = 4.5e6 / 286;
constexpr double kStereoTone = 982.5, kDualTone = 922.5;
constexpr double kMainDev = 25000;

std::vector<float> lowpass(double cutoff, int n) {   // cutoff in cycles a sample, Blackman window, unit gain
    std::vector<float> t((size_t)n);
    double sum = 0;
    for (int i = 0; i < n; i++) {
        const double x = i - (n - 1) / 2.0;
        const double s = x == 0 ? 2 * cutoff : std::sin(2 * kPi * cutoff * x) / (kPi * x);
        const double w = 0.42 - 0.5 * std::cos(2 * kPi * i / (n - 1)) + 0.08 * std::cos(4 * kPi * i / (n - 1));
        t[(size_t)i] = (float)(s * w); sum += s * w;
    }
    for (auto& v : t) v = (float)(v / sum);
    return t;
}

// a symmetric FIR over a history kept twice, so the newest n samples are always in one piece
struct Line {
    std::vector<float> h; size_t n = 0, p = 0;
    void init(size_t len) { n = len; h.assign(2 * n, 0.f); p = 0; }
    void push(float v) { h[p] = h[p + n] = v; if (++p == n) p = 0; }
    float dot(const std::vector<float>& t) const {
        const float* x = &h[p];
        float a[4] = {0, 0, 0, 0};
        size_t i = 0;
        for (; i + 4 <= n; i += 4) for (int k = 0; k < 4; k++) a[k] += t[i + k] * x[i + k];
        float s = a[0] + a[1] + a[2] + a[3];
        for (; i < n; i++) s += t[i] * x[i];
        return s;
    }
};
}   // namespace

// ------------------------------------------------------------------------------------------------ transmitter

struct AtvMtsTx::Impl {
    int kind;
    Pull pull;
    static constexpr int kTaps = 48;             // of 48 kHz sound
    std::vector<float> phase[4];                 // 48 -> 192 kHz, cut at 14.5 kHz: nothing of the sound reaches the pilot
    Line hl, hr;
    BtscCompander comp{192000};
    uint64_t i48 = 0;
    std::vector<float> out; uint64_t base = 0;   // out[0] is sample `base`
    double preA, prevM = 0, prevS = 0;
    float m0 = 0, s0 = 0;                        // the last main and sub values at 192 kHz
    double th = 0, sub = 0, tone = 0;            // phases: fH, the FM subcarrier, the control tone's modulation

    Impl(int k, Pull p) : kind(k), pull(std::move(p)) {
        const std::vector<float> t = lowpass(14.5e3 / 192000, kTaps * 4);
        for (int q = 0; q < 4; q++) {            // output q of a step weighs the oldest sample first
            phase[q].resize(kTaps);
            for (int i = 0; i < kTaps; i++) phase[q][(size_t)i] = 4 * t[(size_t)((kTaps - 1 - i) * 4 + q)];
        }
        hl.init(kTaps); hr.init(kTaps);
        preA = 1.0 - std::exp(-1.0 / (75e-6 * 192000));
    }
    double emph(double x, double& prev) const { const double y = (x - (1 - preA) * prev) / preA; prev = x; return std::min(1.0, std::max(-1.0, y)); }
    void more() {
        float l = 0, r = 0;
        pull(i48++, l, r);
        hl.push(l); hr.push(r);
        const bool btsc = kind == kMtsBtscStereo || kind == kMtsBtscSap, both = kind == kMtsBtscStereo || kind == kMtsEiajStereo;
        const double w = 2 * kPi * kFh / kRate;
        for (int q = 0; q < 4; q++) {
            const double L = hl.dot(phase[q]), R = hr.dot(phase[q]);
            const float m1 = (float)emph(both ? 0.5 * (L + R) : L, prevM);
            const double d = both ? 0.5 * (L - R) : R;
            const float s1 = btsc ? std::min(1.f, std::max(-1.f, comp.compress((float)d))) : (float)emph(d, prevS);
            for (int j = 0; j < 4; j++) {
                const float f = 0.25f * (float)(j + 1), m = m0 + f * (m1 - m0), s = s0 + f * (s1 - s0);
                th += w; if (th > 4 * kPi) th -= 4 * kPi;      // 3.5 fH repeats after two turns
                double v = m * kMainDev;
                if (kind == kMtsBtscStereo) v += 5000 * std::cos(th) + s * 50000.0 * std::cos(2 * th);
                else {
                    sub += 2 * kPi * ((btsc ? 5 : 2) * kFh + 10000.0 * s) / kRate; if (sub > 2 * kPi) sub -= 2 * kPi;
                    v += (kind == kMtsEiajStereo ? 20000 : 15000) * std::cos(sub);
                    if (!btsc) {
                        tone += 2 * kPi * (both ? kStereoTone : kDualTone) / kRate; if (tone > 2 * kPi) tone -= 2 * kPi;
                        v += 2000 * (1 + 0.6 * std::sin(tone)) * std::cos(3.5 * th);
                    }
                }
                out.push_back((float)v);
            }
            m0 = m1; s0 = s1;
        }
        if (out.size() > 65536) { const size_t d = out.size() - 2048; out.erase(out.begin(), out.begin() + (std::ptrdiff_t)d); base += d; }
    }
};

AtvMtsTx::AtvMtsTx(int kind, Pull pull) : p_(std::make_unique<Impl>(kind, std::move(pull))) {}
AtvMtsTx::~AtvMtsTx() = default;
float AtvMtsTx::at(uint64_t i) {
    while (p_->base + p_->out.size() <= i) p_->more();
    return i < p_->base ? 0.f : p_->out[(size_t)(i - p_->base)];
}

// ------------------------------------------------------------------------------------------------ receiver (EIAJ)

struct EiajRx::Impl {
    double rate = 0;
    // the control tone: mixed down from 3.5 fH, its level and the two tones that may modulate it
    std::complex<double> osc{1, 0}, oscW, ct[3], tS{1, 0}, tSw, tD{1, 0}, tDw, aS{0, 0}, aD{0, 0};
    double env = 0, hold = 0;
    int mode = 0;
    // the sound
    std::vector<float> lpMain, lpSub, lpOut;
    Line hm, hi, hq, om, os;
    std::complex<double> sub{1, 0}, subW;
    std::complex<float> prev{1, 0};
    int odd = 0;
    double r2 = 0, dA = 0, dm = 0, ds = 0, pos = 0;
    float pl = 0, pr = 0;
    uint64_t n = 0;
    double aEnv = 0, aTone = 0, aCt = 0;

    void configure(double r) {
        rate = r; r2 = r / 2;
        oscW = std::polar(1.0, -2 * kPi * 3.5 * kFh / r); subW = std::polar(1.0, -2 * kPi * 2 * kFh / r);
        tSw = std::polar(1.0, -2 * kPi * kStereoTone / r); tDw = std::polar(1.0, -2 * kPi * kDualTone / r);
        aCt = 1 - std::exp(-2 * kPi * 4000 / r); aEnv = 1 - std::exp(-1 / (0.05 * r)); aTone = 1 - std::exp(-1 / (0.08 * r));
        lpMain = lowpass(17e3 / r, 128); lpSub = lpMain; lpOut = lowpass(14.5e3 / r2, 64);
        dA = 1.0 - std::exp(-1.0 / (75e-6 * r2));
        reset();
    }
    void reset() {
        osc = tS = tD = sub = 1; ct[0] = ct[1] = ct[2] = aS = aD = 0; env = hold = 0; mode = 0; prev = {1, 0}; odd = 0; dm = ds = pos = 0; pl = pr = 0; n = 0;
        hm.init(lpMain.size()); hi.init(lpSub.size()); hq.init(lpSub.size()); om.init(lpOut.size()); os.init(lpOut.size());
    }
    void process(const float* dev, size_t cnt, bool second, std::vector<float>& l, std::vector<float>& r) {
        for (size_t i = 0; i < cnt; i++) {
            const double d = dev[i];
            // three poles at 4 kHz: the subcarrier on 2 fH deviates the carrier ten times as much as the control tone does, 24 kHz further down
            ct[0] += aCt * (d * osc - ct[0]); ct[1] += aCt * (ct[0] - ct[1]); ct[2] += aCt * (ct[1] - ct[2]); osc *= oscW;
            const double e = 2 * std::abs(ct[2]);
            env += aEnv * (e - env);
            aS += aTone * ((e - env) * tS - aS); aD += aTone * ((e - env) * tD - aD); tS *= tSw; tD *= tDw;
            if ((++n & 1023) == 0) {
                osc /= std::abs(osc); tS /= std::abs(tS); tD /= std::abs(tD); sub /= std::abs(sub);
                const double s = 2 * std::abs(aS), q = 2 * std::abs(aD), best = std::max(s, q);
                const bool ok = env > 700 && env < 4500 && best > 0.3 * env && std::max(s, q) > 1.6 * std::min(s, q);
                hold = ok ? std::min(0.3, hold + 1024 / rate) : std::max(0.0, hold - 1024 / rate);
                if (hold > 0.15 && ok) mode = s > q ? 1 : 2;
                if (hold < 0.02) mode = 0;
            }
            if (!mode) continue;
            hm.push((float)d); hi.push((float)(d * sub.real())); hq.push((float)(d * sub.imag())); sub *= subW;
            if ((odd ^= 1)) continue;
            const float main = hm.dot(lpMain) / (float)kMainDev;
            const std::complex<float> v(hi.dot(lpSub), hq.dot(lpSub));
            const float sf = std::arg(v * std::conj(prev)) / (2 * (float)kPi) * (float)r2 / 10000.f; prev = v;
            om.push(main); os.push(std::min(1.5f, std::max(-1.5f, sf)));
            dm += dA * (om.dot(lpOut) - dm); ds += dA * (os.dot(lpOut) - ds);
            const float L = mode == 1 ? (float)(dm + ds) : (float)(second ? ds : dm), R = mode == 1 ? (float)(dm - ds) : L;
            pos += 48000;
            if (pos >= r2) {   // 48 kHz: linear between the samples of the band-limited sound
                pos -= r2;
                const float f = (float)(1 - pos / 48000);
                l.push_back(pl + f * (L - pl)); r.push_back(pr + f * (R - pr));
            }
            pl = L; pr = R;
        }
    }
};

EiajRx::EiajRx() : p_(std::make_unique<Impl>()) {}
EiajRx::~EiajRx() = default;
void EiajRx::configure(double rate) { p_->configure(rate); }
void EiajRx::reset() { if (p_->rate > 0) p_->reset(); }
void EiajRx::process(const float* dev, size_t n, bool second, std::vector<float>& l, std::vector<float>& r) { if (p_->rate > 0) p_->process(dev, n, second, l, r); }
EiajStatus EiajRx::status() const { return {p_->mode, p_->env / 1e3}; }

} // namespace dect2
