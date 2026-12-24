// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sound carrier of analog TV, any raster, received: see atv_nbtv_sound_rx.h.
#include "atv_nbtv_sound_rx.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

using namespace atvdsp;

double nbtvSoundAutoOffsetHz(double pictureHz, int pictureMod, double soundHz) {
    // just above the picture's upper edge, with a guard of a tenth of the picture (at least 2 kHz)
    const double upper = pictureMod == kNbtvUsb || pictureMod == kNbtvVsb ? pictureHz : pictureMod == kNbtvLsb ? 0.1 * pictureHz : 0.5 * pictureHz;
    return upper + std::max(2e3, 0.1 * pictureHz) + 0.5 * soundHz;
}

void NbtvSoundRx::configure(double fs, const NbtvSoundRxOpts& o, double pictureHz, int pictureMod) {
    o_ = o; fs_ = fs; picHz_ = pictureHz; picMod_ = pictureMod;
    o_.audioBwHz = std::min(15e3, std::max(500.0, o.audioBwHz)); o_.devHz = std::min(100e3, std::max(1e3, o.devHz));
    on_ = o.mode != kNbtvSoundRxOff && fs > 0;
    place_ = -1; places_.clear(); spec_.clear(); nSpec_ = 0; skip_ = 0;
    if (on_) setup(o.mode == kNbtvSoundRxAm ? kNbtvSoundAm : kNbtvSoundWfm);
    else { mod_ = kNbtvSoundOff; present_ = false; }
}

void NbtvSoundRx::setup(int mod) {
    mod_ = mod;
    NbtvSoundConfig c; c.mod = mod; c.audioBwHz = o_.audioBwHz; c.devHz = o_.devHz;
    const double w = nbtvSoundWidthHz(c), half = 0.5 * w * (mod == kNbtvSoundAm ? 1.1 : 1.0) + 500;
    off_ = std::fabs(o_.offsetHz) >= 50 ? o_.offsetHz : place_ >= 0 && place_ < (int)places_.size() ? places_[(size_t)place_] : nbtvSoundAutoOffsetHz(picHz_, picMod_, w);
    fits_ = std::fabs(off_) + 0.5 * w < 0.49 * fs_;
    const int d1 = std::max(1, (int)std::floor(fs_ / std::max(400e3, 8 * half)));
    const double fs1 = fs_ / d1;
    const int d2 = std::max(1, (int)std::floor(fs1 / std::max(3 * half, 24e3)));
    fs2_ = fs1 / d2;
    s1_.design(lowpass(half, std::max(1.5 * half, fs1 - 1.5 * half), fs_, 60, 255), d1);
    s2_.design(lowpass(half, std::min(1.35 * half + 1e3, 0.5 * fs2_), fs1, 60, 511), d2);
    // the channel: the picture's edge is as near as the guard, and its carrier (much stronger) not far behind it in LSB
    const double guard = std::max(1500.0, std::min(0.15 * w, std::max(2e3, 0.1 * picHz_)));
    sc_.design(lowpass(0.5 * w, std::min(0.5 * w + guard, 0.49 * fs2_), fs2_, 60, 255), 1);
    sa_.design(lowpass(o_.audioBwHz, std::min(1.4 * o_.audioBwHz + 500, 0.49 * fs2_), fs2_, 50, 255), 1);
    rs_.configure(fs2_, 48000.0);
    deK_ = 1 - std::exp(-1 / (50e-6 * fs2_));
    reset();
}

void NbtvSoundRx::reset() {
    s1_.reset(); s2_.reset(); if (!sc_.h.empty()) sc_.reset(); if (!sa_.h.empty()) sa_.reset();
    rs_.reset();
    ph_ = 0; trim_ = 0; prev_ = cf32(1, 0); de_ = 0; env_ = 0; gain_ = 0; present_ = false; bad_ = good_ = 0;
    sumA_ = sumAA_ = sumF_ = sumFF_ = maxF_ = sumS_ = 0; nStat_ = nS_ = 0; devKhz_ = 0; levelDb_ = -120;
}

void NbtvSoundRx::next() {
    const bool both = o_.mode == kNbtvSoundRxAuto, byHand = std::fabs(o_.offsetHz) >= 50;
    if (both && mod_ == kNbtvSoundWfm) { setup(kNbtvSoundAm); return; }
    if (!byHand && ++place_ >= (int)places_.size()) {   // all tried: from the start, with a new look at the spectrum
        place_ = -1;
        places_.clear();
        const int N = (int)spec_.size();
        if (nSpec_ >= 8) {
            // the picture's upper edge up to twice as far as the sound belongs: a picture with another deviation or filter than set here
            NbtvSoundConfig c; c.mod = kNbtvSoundWfm; c.audioBwHz = o_.audioBwHz; c.devHz = o_.devHz;
            const double bin = fs_ / N, w = nbtvSoundWidthHz(c), edge = nbtvSoundAutoOffsetHz(picHz_, picMod_, 0) - std::max(2e3, 0.1 * picHz_);
            const int lo = (int)((edge + carrier_) / bin), hi = std::min((int)((2 * edge + 2 * w + 20e3 + carrier_) / bin), N / 2 - 2);
            const int h = std::max(1, (int)(0.5 * o_.audioBwHz / bin));
            std::vector<double> p;
            for (int k = lo; k <= hi; k++) { double s = 0; for (int j = -h; j <= h; j++) s += spec_[(size_t)(((k + j) % N + N) % N)]; p.push_back(s); }
            if (p.size() > 8) {
                std::vector<double> q = p;
                std::nth_element(q.begin(), q.begin() + (long)(q.size() / 4), q.end());
                const double floor = q[q.size() / 4];
                for (int i = 0; i < 4; i++) {   // the strongest, then the strongest beside it ...
                    const size_t at = (size_t)(std::max_element(p.begin(), p.end()) - p.begin());
                    if (p[at] < 4 * floor || p[at] <= 0) break;
                    const int half = std::max(1, (int)(0.5 * w / bin));
                    double sw = 0, sk = 0;   // its centre of mass, as wide as wide FM is
                    for (int k = std::max(lo, lo + (int)at - half); k <= lo + (int)at + half; k++) { const double v = spec_[(size_t)((k % N + N) % N)]; sw += v; sk += v * k; }
                    places_.push_back(sk / sw * bin - carrier_);
                    for (int k = (int)at - half; k <= (int)at + half; k++) if (k >= 0 && k < (int)p.size()) p[(size_t)k] = 0;
                }
            }
        }
        std::fill(spec_.begin(), spec_.end(), 0.0); nSpec_ = 0;
        if (!places_.empty()) place_ = 0;
    }
    setup(o_.mode == kNbtvSoundRxAm ? kNbtvSoundAm : kNbtvSoundWfm);
}

void NbtvSoundRx::look(const cf32* x, size_t n) {
    constexpr int L = 14, N = 1 << L;
    if (std::fabs(o_.offsetHz) >= 50 || nSpec_ >= 64) return;
    if (spec_.empty()) { spec_.assign(N, 0.0); fr_.clear(); fi_.clear(); }
    size_t at = std::min(skip_, n);
    skip_ -= at;
    for (; at < n && fr_.size() < (size_t)N; at++) { fr_.push_back(x[at].real()); fi_.push_back(x[at].imag()); }   // it comes in blocks of any size
    if (fr_.size() < (size_t)N) return;
    for (int k = 0; k < N; k++) {
        const float w = (float)(0.5 - 0.5 * std::cos(2 * kPi * k / N));
        fr_[(size_t)k] *= w; fi_[(size_t)k] *= w;
    }
    fftSplit(fr_.data(), fi_.data(), L, false);
    for (int k = 0; k < N; k++) spec_[(size_t)k] += (double)fr_[(size_t)k] * fr_[(size_t)k] + (double)fi_[(size_t)k] * fi_[(size_t)k];
    fr_.clear(); fi_.clear();
    nSpec_++;
    skip_ = (size_t)(0.02 * fs_);
}

bool NbtvSoundRx::process(const cf32* x, size_t n, std::vector<float>& out) {
    if (!on_ || !fits_ || !n) return false;
    if (!present_) look(x, n);
    mi_.resize(n); mq_.resize(n);
    const double w = -2 * kPi * (carrier_ + off_ + trim_) / fs_;
    const double rc = std::cos(w), rs = std::sin(w);
    double c = std::cos(ph_), s = std::sin(ph_);
    for (size_t k = 0; k < n; k++) {
        const float cf = (float)c, sf = (float)s, a = x[k].real(), b = x[k].imag();
        mi_[k] = a * cf - b * sf; mq_[k] = a * sf + b * cf;
        const double c1 = c * rc - s * rs; s = s * rc + c * rs; c = c1;
    }
    ph_ = std::remainder(ph_ + w * (double)n, 2 * kPi);
    const size_t n1 = s1_.run(mi_.data(), mq_.data(), n, ai_, aq_);
    const size_t n2b = n1 ? s2_.run(ai_.data(), aq_.data(), n1, gi_, gq_) : 0;
    const size_t n2 = n2b ? sc_.run(gi_.data(), gq_.data(), n2b, bi_, bq_) : 0;
    if (!n2) return true;
    d_.resize(n2);
    for (size_t k = 0; k < n2; k++) {
        const cf32 z(bi_[k], bq_[k]), pr = z * std::conj(prev_);
        prev_ = z;
        const double f = std::atan2((double)pr.imag(), (double)pr.real()) * fs2_ / (2 * kPi), a = std::sqrt((double)std::norm(z));
        if (mod_ == kNbtvSoundAm) {
            env_ = env_ > 0 ? env_ + (a - env_) / (0.1 * fs2_) : a;
            d_[k] = env_ > 1e-12 ? (float)((a / env_ - 1) / 0.8) : 0.f;
        } else {
            de_ += (f / o_.devHz - de_) * deK_;
            d_[k] = (float)de_;
        }
        sumA_ += a; sumAA_ += a * a; sumF_ += f; sumFF_ += f * f; maxF_ = std::max(maxF_, std::fabs(f)); nStat_++;
    }
    if (nStat_ >= (size_t)(0.05 * fs2_)) {
        const double N = (double)nStat_, m = sumA_ / N, cv = m > 1e-12 ? std::sqrt(std::max(0.0, sumAA_ / N - m * m)) / m : 1, mean = sumF_ / N;
        const double fr = std::sqrt(std::max(0.0, sumFF_ / N - mean * mean));
        // FM: an envelope that stands still, on a carrier in the middle of the channel. AM: a carrier that keeps its frequency. Noise alone is neither
        // (its envelope varies by half its mean and its frequency over the whole channel)
        // an AM carrier is told from wide FM by an envelope that moves while the frequency stands (noise moves both)
        const bool am = cv > 0.05 && fr < 0.12 * cv * fs2_;
        const bool is = mod_ == kNbtvSoundWfm ? !(am && o_.mode == kNbtvSoundRxAuto) && cv < (present_ ? 0.42 : 0.33) && std::fabs(mean) < 0.5 * o_.devHz
                                              : fr < (present_ ? 0.24 : 0.16) * o_.audioBwHz * 2 && std::fabs(mean) < 0.5 * o_.audioBwHz;
        good_ = is ? good_ + 1 : 0; bad_ = is ? 0 : bad_ + 1;
        if (good_ >= 3) present_ = true;
        if (bad_ >= (present_ ? 6 : 1)) present_ = false;
        if (is) {   // the carrier's own error, slowly (speech is not symmetrical for a moment)
            const double lim = mod_ == kNbtvSoundAm ? 0.5 * o_.audioBwHz : 0.4 * o_.devHz;
            trim_ = std::max(-lim, std::min(lim, trim_ + (mod_ == kNbtvSoundAm ? 0.4 : 0.05) * mean));
        }
        devKhz_ = mod_ == kNbtvSoundWfm && present_ ? (float)(maxF_ / 1e3) : 0.f;
        sumA_ = sumAA_ = sumF_ = sumFF_ = maxF_ = 0; nStat_ = 0;
        if (!present_ && bad_ >= 12) { next(); return true; }   // 0.6 s each
    }
    zero_.assign(n2, 0.f);
    const size_t na = sa_.run(d_.data(), zero_.data(), n2, ci_, cq_);
    ri_.resize(na);
    for (size_t k = 0; k < na; k++) ri_[k] = cf32(ci_[k], 0.f);
    ro_.clear();
    rs_.process(ri_.data(), na, ro_);
    for (const cf32& v : ro_) {
        gain_ += ((present_ ? 1.0 : 0.0) - gain_) * 2e-3;       // in and out without a click
        const float y = (float)std::max(-1.0, std::min(1.0, v.real() * gain_));
        out.push_back(y);
        sumS_ += (double)y * y;
        if (++nS_ >= 12000) { levelDb_ = (float)(10 * std::log10(std::max(1e-12, sumS_ / (double)nS_))); sumS_ = 0; nS_ = 0; }
    }
    return true;
}

} // namespace dect2
