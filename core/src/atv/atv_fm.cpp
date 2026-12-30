// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "atv_fm.h"
#include "atv_dsp.h"
#include "atv_fm_kernels.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

void AtvFmDemod::configure(double fs) {
    fs_ = fs;
    decim_ = std::max(1, (int)std::floor(fs / 9.5e6));
    fv_ = fs / decim_;
    // the video band (a colour subcarrier at 4.43 MHz with its sidebands) passes, what is above 5.4 MHz (the audio subcarriers at 6 MHz and more,
    // and what would fold into the band at 10 Msps) is down by 45 dB
    taps_ = atvdsp::lowpass(std::min(4.6e6, 0.46 * fv_), std::min(5.4e6, 0.54 * fv_), fs, 45, 255);
    nTaps_ = (int)((taps_.size() + 7) & ~(size_t)7);
    taps_.resize((size_t)nTaps_, 0.f);
    if (emphLines_) emph_.configure(fs, emphLines_, false);
    reset();
}

namespace {
constexpr int kHilbertHalf = 2 * fmvec::kHilbertTaps - 1;   // the Hilbert filter has 31 taps and a delay of 15 samples (1.5 us at 10 Msps)
}

void AtvFmDemod::reset() {
    prev_[0] = 1; prev_[1] = 0;
    emph_.reset(); raw_.clear();
    phase_ = 0;
    buf_.assign((size_t)nTaps_, 0.f); bufN_ = buf_.size();
    hist_.assign((size_t)2 * kHilbertHalf, 0.f);
    v_.clear(); q_.clear();
    if (hil_.empty()) {   // h[k] = 2 / (pi k) for odd k, Hamming window; h is odd in k
        for (int j = 0; j < (kHilbertHalf + 1) / 2; j++) {
            const int k = 2 * j + 1;
            hil_.push_back((float)(2.0 / (M_PI * k) * (0.54 + 0.46 * std::cos(M_PI * k / (kHilbertHalf + 1)))));
        }
    }
}

size_t AtvFmDemod::process(const cf32* x, size_t n) {
    if (nTaps_ == 0 || !n) return 0;
    // radians per sample -> Hz -> a swing of 16 MHz peak to peak is about 1; sync tip at the maximum
    const float sc = (float)((syncLow_ ? -1.0 : 1.0) * fs_ / (2 * M_PI) / 8e6);
    const size_t len = bufN_ + n;
    if (buf_.size() < len + 8) buf_.resize(len + 8);         // the discriminator writes whole groups of eight
    float* d = buf_.data() + bufN_;
    fmvec::discriminate(x, n, prev_[0], prev_[1], d);
    for (size_t k = 0; k < n; k++) d[k] *= sc;
    raw_.clear();
    if (keepRaw_) { raw_.resize(n); for (size_t k = 0; k < n; k++) raw_[k] = cf32(d[k], 0.f); }
    if (emphLines_) for (size_t k = 0; k < n; k++) d[k] = (float)emph_.step(d[k]);
    // the low-pass, only at the samples that are kept, behind the video samples the Hilbert filter reaches back to
    const size_t nT = (size_t)nTaps_, D = (size_t)decim_, H = (size_t)kHilbertHalf;
    const size_t nOut = phase_ + nT <= len ? (len - nT - phase_) / D + 1 : 0;
    if (hist_.size() < 2 * H + nOut) hist_.resize(2 * H + nOut);
    fmvec::decimFir(buf_.data() + phase_, taps_.data(), nTaps_, decim_, hist_.data() + 2 * H, nOut);
    // forget what the next window no longer reaches back to
    const size_t s = phase_ + nOut * D, drop = std::min(s, len);
    bufN_ = len - drop;
    std::memmove(buf_.data(), buf_.data() + drop, bufN_ * sizeof(float));
    phase_ = s - drop;
    // the analytic signal: output m (delayed by kHilbertHalf) reads hist_[m .. m + 30]
    v_.assign(hist_.begin() + kHilbertHalf, hist_.begin() + kHilbertHalf + (std::ptrdiff_t)nOut);
    q_.resize(nOut);
    fmvec::hilbert(hist_.data() + H, hil_.data(), q_.data(), nOut);
    std::memmove(hist_.data(), hist_.data() + nOut, 2 * H * sizeof(float));
    return nOut;
}

} // namespace dect2
