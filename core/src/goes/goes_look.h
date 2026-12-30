// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Is there a PSK signal in a few milliseconds of raw samples, and where is its carrier? For the rest on noise of goes_rx.cpp.
//
// The samples go through one large transform a block. In a capture much wider than the signal its power spectrum shows the strongest band as
// wide as the signal. The bins of a band times the matched filter, transformed back, are the filtered signal at a low rate; its second
// (BPSK) or fourth (QPSK) power has a line at that multiple of the carrier offset.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2::goes {

class CarrierLook {
public:
    struct Line { double hz = 0, peak = 0; };      // from the dial; times the spectrum beside it

    // dec: whole samples the capture has more than the signal needs
    void configure(double rate, double symbolRate, int mult, int dec, bool wide) {
        rate_ = rate; sym_ = symbolRate; mult_ = mult; wide_ = wide;
        ratio_ = 1;
        while (ratio_ * 2 <= dec) ratio_ *= 2;
        n_ = ratio_ >= 8 ? 1024 : 4096;            // a low symbol rate: a short look is enough for its line and costs less
        first_ = ratio_ >= 8 ? 2 : 4;
        big_ = n_ * ratio_;
        binHz_ = rate / big_;
        inFft_ = std::make_unique<Fft>(big_);
        fft_ = std::make_unique<Fft>(n_);
        const auto hann = [](int n) {
            std::vector<float> w((size_t)n);
            for (int i = 0; i < n; i++) w[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * math::kPi * (i + 0.5) / n));
            return w;
        };
        winIn_ = hann(big_); win_ = hann(n_);
        filt_.assign((size_t)n_, 0.f);             // root raised cosine, roll-off 0.5
        for (int k = 0; k < n_; k++) {
            const double f = std::fabs((k < n_ / 2 ? k : k - n_) * binHz_) / symbolRate;
            filt_[(size_t)k] = (float)(f <= 0.25 ? 1 : f >= 0.75 ? 0 : std::cos(math::kPi * (f - 0.25)));
        }
    }
    size_t blockLen() const { return (size_t)big_; }
    size_t lookLen() const { return first_ * (size_t)big_; }    // the least find() needs
    double lineBinHz() const { return binHz_ / mult_; }

    // skip(hz, width in Hz): leave this line out
    template<class Skip> bool find(const cf32* x, size_t blocks, double dialHz, Skip&& skip, Line& out) {
        // a first opinion on the last blocks; what may be a line is then looked for in all of them
        const size_t first = std::min(blocks, first_);
        loaded_ = nullptr;
        const cf32* tail = x + (blocks - first) * (size_t)big_;
        load(tail, first);
        double at[2];
        const int places = candidates(dialHz, at);
        for (int i = 0; i < places; i++) {
            load(tail, first);
            Line l;
            if (!line(at[i], first, kHintSigma, dialHz, skip, l)) continue;
            // a steady carrier has a line in every power: without the carriers the line of a signal is still there
            dropCarriers();
            if (!line(at[i], first, kHintSigma, dialHz, skip, l)) continue;
            if (line(at[i], first, kSigma, dialHz, skip, out)) return true;
            if (blocks == first) continue;
            load(x, blocks);
            dropCarriers();
            if (line(at[i], blocks, kSigma, dialHz, skip, out)) return true;
        }
        return false;
    }

private:
    // how far above the noise a line has to be, in standard deviations: plain noise passes kSigma once in thousands of looks
    static constexpr double kSigma = 6, kHintSigma = 4.5;

    void load(const cf32* x, size_t blocks) {
        if (x == loaded_ && blocks == loadedBlocks_ && !dropped_) return;
        loaded_ = x; loadedBlocks_ = blocks; dropped_ = false;
        spec_.resize(blocks * (size_t)big_);
        for (size_t b = 0; b < blocks; b++) {
            cf32* s = &spec_[b * (size_t)big_];
            const cf32* v = x + b * (size_t)big_;
            for (int i = 0; i < big_; i++) s[i] = cf32(v[i].real() * winIn_[(size_t)i], v[i].imag() * winIn_[(size_t)i]);
            inFft_->forward(s);
        }
    }

    // Where to look: the strongest band as wide as the signal, when it stands out and is clearly off the dial, then the dial itself
    int candidates(double dialHz, double at[2]) {
        if (!wide_) { at[0] = dialHz; return 1; }
        std::vector<float> psd((size_t)big_, 0.f);
        const size_t blocks = spec_.size() / (size_t)big_;
        for (size_t b = 0; b < blocks; b++) for (int i = 0; i < big_; i++) psd[(size_t)i] += std::norm(spec_[b * (size_t)big_ + (size_t)i]);
        std::vector<float> srt(psd);
        std::nth_element(srt.begin(), srt.begin() + big_ / 2, srt.end());
        const float med = std::max(1e-30f, srt[(size_t)big_ / 2]), clip = 4 * med;    // a spur counts as at most four times the floor
        const int w = std::max(3, (int)std::ceil(1.5 * sym_ / binHz_));
        double run = 0, best = 0;
        int bi = 0;
        for (int i = 0; i < w; i++) run += std::min(psd[(size_t)i], clip);
        for (int i = 0; i < big_; i++) {
            if (run > best) { best = run; bi = i; }
            run += (double)std::min(psd[(size_t)((i + w) % big_)], clip) - std::min(psd[(size_t)i], clip);
        }
        int n = 0;
        if (best / (w * (double)med) > std::max(1.12, 1.0 + 6.0 / std::sqrt((double)blocks * w))) {
            const double c = std::fmod(bi + w / 2.0, (double)big_), f = (c < big_ / 2.0 ? c : c - big_) * binHz_;
            if (std::fabs(std::remainder(f - dialHz, rate_)) > 0.15 * sym_) at[n++] = f;
        }
        at[n++] = dialHz;
        return n;
    }

    template<class Skip> bool line(double centreHz, size_t blocks, double sigma, double dialHz, Skip&& skip, Line& out) {
        const size_t N = (size_t)n_;
        std::vector<float> pow(N, 0.f);
        std::vector<cf32> v(N);
        const int c = (int)std::lround(centreHz / binHz_);
        for (size_t b = 0; b < blocks; b++) {
            const cf32* s = &spec_[b * (size_t)big_];
            for (int k = 0; k < n_; k++) {
                const int j = c + (k < n_ / 2 ? k : k - n_);
                v[(size_t)k] = s[((j % big_) + big_) % big_] * filt_[(size_t)k];
            }
            fft_->inverse(v.data());
            for (size_t i = 0; i < N; i++) {
                float a = v[i].real(), q = v[i].imag();
                const float g = 1.f / std::sqrt(a * a + q * q + 1e-30f);    // by the amplitude first: a strong moment does not count more
                a *= g; q *= g;
                for (int m = mult_; m > 1; m /= 2) { const float t = a * a - q * q; q = 2 * a * q; a = t; }
                v[i] = cf32(a * win_[i], q * win_[i]);
            }
            fft_->forward(v.data());
            for (size_t i = 0; i < N; i++) pow[i] += std::norm(v[i]);
        }
        // the strongest line, or group of bins (an oscillator with phase noise smears the line), against the bins beside it: the noise itself
        // is shaped by the filter
        const int side = 128, pad = side + 32;
        std::vector<double> sum(N + 2 * (size_t)pad + 1, 0.0);
        for (int i = 0; i < n_ + 2 * pad; i++) sum[(size_t)i + 1] = sum[(size_t)i] + pow[(size_t)((i - pad + n_) % n_)];
        double top = 1;
        bool found = false;
        for (int w : {1, 5, 13, 33}) {
            if (w > 1 && w * lineBinHz() > 0.4 * sym_) break;
            const double dof = (double)blocks * (w == 1 ? 1 : w / 2.0);
            const double root = 1 - 1 / (9 * dof) + sigma / (3 * std::sqrt(dof)), thr = root * root * root + (w == 1 ? 0 : 0.1);
            const int h = w / 2, guard = h + 8;
            for (int k = 0; k < n_; k++) {
                const int i = k + pad;
                const auto part = [&](int from, int to) { return sum[(size_t)to] - sum[(size_t)from]; };
                const double beside = (part(i - guard - side + h, i - guard) + part(i + guard + 1, i + guard + 1 + side - h)) / (2 * (side - h));
                const double peak = part(i - h, i + h + 1) / (w * std::max(1e-30, beside));
                if (!(peak > top * thr)) continue;
                double at = k < n_ / 2 ? k : k - n_;
                if (w == 1) {
                    const double l = pow[(size_t)((k + n_ - 1) % n_)], m = pow[(size_t)k], r = pow[(size_t)((k + 1) % n_)], d = l - 2 * m + r;
                    if (d < -1e-20) at += std::max(-0.5, std::min(0.5, 0.5 * (l - r) / d));
                }
                const double hz = std::remainder(c * binHz_ - dialHz, rate_) + at * lineBinHz();
                if (skip(hz, (h + 4) * lineBinHz())) continue;
                top = peak / thr; out.hz = hz; out.peak = peak; found = true;
            }
        }
        return found;
    }

    // Bins far above their neighbours are carriers: a modulated signal is flat over so few bins
    void dropCarriers() {
        constexpr int kGuard = 16, kReach = 64;
        dropped_ = true;
        std::vector<double> sum((size_t)(big_ + 2 * kReach) + 1, 0.0);
        std::vector<int> drop;
        for (size_t b = 0; b < spec_.size(); b += (size_t)big_) {
            cf32* s = &spec_[b];
            for (int k = 0; k < big_ + 2 * kReach; k++) sum[(size_t)k + 1] = sum[(size_t)k] + std::norm(s[(k - kReach + big_) % big_]);
            drop.clear();
            for (int k = 0; k < big_; k++) {
                const double lo = sum[(size_t)(k + kReach - kGuard)] - sum[(size_t)k], hi = sum[(size_t)(k + 2 * kReach)] - sum[(size_t)(k + kReach + kGuard)];
                if (std::norm(s[k]) * (2 * (kReach - kGuard)) > 30 * (lo + hi)) drop.push_back(k);
            }
            for (int k : drop) s[k] = 0;
        }
    }

    double rate_ = 0, sym_ = 0, binHz_ = 0;
    int mult_ = 2, ratio_ = 1, n_ = 4096, big_ = 4096;
    bool wide_ = false, dropped_ = false;
    const cf32* loaded_ = nullptr;
    size_t loadedBlocks_ = 0, first_ = 4;
    std::unique_ptr<Fft> inFft_, fft_;
    std::vector<float> winIn_, win_, filt_;
    std::vector<cf32> spec_;
};

} // namespace dect2::goes
