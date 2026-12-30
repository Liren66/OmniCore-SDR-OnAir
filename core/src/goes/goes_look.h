// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Is there a PSK signal in a few milliseconds of raw samples, and where is its carrier? For the rest on noise of goes_rx.cpp.
//
// The samples go through one large transform a block. In a capture much wider than the signal its power spectrum shows the strongest band as
// wide as the signal. The bins of a band times the matched filter, transformed back, are the filtered signal at a low rate; its second
// (BPSK) or fourth (QPSK) power has a line at that multiple of the carrier offset. The line repeats every (low rate) / 2 or / 4 of offset, less
// than the capture is wide: of the offsets it may stand for, the one whose matched filter shows it best is the signal's.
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
    struct Line { double hz = 0, peak = 0; int width = 1; };      // from the dial; times the spectrum beside it; bins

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

    enum Found { Nothing, Again, New };
    // skip(hz, width in Hz): an offset that did not lock; only when no other line or offset is left it is found Again
    template<class Skip> Found find(const cf32* x, size_t blocks, double dialHz, Skip&& skip, Line& out) {
        // a first opinion on the last blocks; what may be a line is then looked for in all of them
        const size_t first = std::min(blocks, first_);
        loaded_ = nullptr;
        const cf32* tail = x + (blocks - first) * (size_t)big_;
        load(tail, first);
        Found found = Nothing;
        double at[2];
        const int places = candidates(dialHz, at);
        for (int i = 0; i < places; i++) {
            std::vector<double> gone;              // lines with no offset left to try
            const auto pass = [&](double hz, double width) {
                return std::any_of(gone.begin(), gone.end(), [&](double g) { return std::fabs(std::remainder(hz - g, repeatHz())) < width; });
            };
            Line l, again;
            while (gone.size() < 8) {
                const size_t used = lineIn(x, blocks, first, at[i], dialHz, pass, l);
                if (used == 0) break;
                if (settle(at[i], used, dialHz, skip, l, again)) { out = l; return New; }
                gone.push_back(l.hz);
                if (found == Nothing) { found = Again; out = again; }
            }
        }
        return found;
    }

private:
    // how far above the noise a line has to be, in standard deviations: plain noise passes kSigma once in thousands of looks
    static constexpr double kSigma = 6, kHintSigma = 4.5;

    double repeatHz() const { return rate_ / (ratio_ * mult_); }

    // the blocks the line was found in, 0: none
    template<class Pass> size_t lineIn(const cf32* x, size_t blocks, size_t first, double centreHz, double dialHz, Pass&& pass, Line& out) {
        load(x + (blocks - first) * (size_t)big_, first);
        Line l;
        if (!line(centreHz, first, kHintSigma, dialHz, pass, l)) return 0;
        // a steady carrier has a line in every power: without the carriers the line of a signal is still there
        dropCarriers();
        if (!line(centreHz, first, kHintSigma, dialHz, pass, l)) return 0;
        if (line(centreHz, first, kSigma, dialHz, pass, out)) return first;
        if (blocks == first) return 0;
        load(x, blocks);
        dropCarriers();
        return line(centreHz, blocks, kSigma, dialHz, pass, out) ? blocks : 0;
    }

    // Which of the offsets the line repeats at? The filter lets the most of the signal through at the right one. (false: skip has them all, the
    // best is in again)
    template<class Skip> bool settle(double centreHz, size_t blocks, double dialHz, Skip&& skip, Line& l, Line& again) {
        const double from = std::remainder(l.hz - (centreHz - dialHz), rate_), step = repeatHz();
        struct Place { double hz, peak; };
        std::vector<Place> places;
        again = Line{0, 0, l.width};
        // seen through the filter's edge, the line a symbol rate beside the carrier's may be the stronger one
        for (int side = -1; side <= 1; side++) for (int j = -2 * mult_ * ratio_; j <= 2 * mult_ * ratio_; j++) {
            const double off = from + side * sym_ / mult_ + j * step;
            if (std::fabs(off) > std::min(1.25 * sym_, rate_ / 2)) continue;
            const int c = spectrum(centreHz + off, blocks);
            const int k = (int)std::lround(std::remainder(centreHz + off - c * binHz_, step) / lineBinHz());
            double peak = 0;
            for (int d = -2; d <= 2; d++) peak = std::max(peak, peakAt((k + d + n_) % n_, l.width));
            places.push_back({std::remainder(centreHz + off, rate_) - dialHz, peak});
            if (peak > again.peak) { again.hz = places.back().hz; again.peak = peak; }
        }
        const Place* top = nullptr;
        for (const Place& p : places)
            if ((!top || p.peak > top->peak) && p.peak - 1 > 0.4 * (again.peak - 1) && !skip(p.hz, (l.width / 2 + 4) * lineBinHz())) top = &p;
        if (top) { l.hz = top->hz; l.peak = top->peak; }
        return top != nullptr;
    }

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

    // Where to look: the strongest band as wide as the signal, when it stands out and is clearly off the dial, and the dial itself. In a
    // capture not much wider than the signal the dial shows nearly every signal and goes first.
    int candidates(double dialHz, double at[2]) {
        std::vector<float> psd((size_t)big_, 0.f);
        const size_t blocks = spec_.size() / (size_t)big_;
        for (size_t b = 0; b < blocks; b++) for (int i = 0; i < big_; i++) psd[(size_t)i] += std::norm(spec_[b * (size_t)big_ + (size_t)i]);
        std::vector<float> srt(psd);
        std::nth_element(srt.begin(), srt.begin() + big_ / 2, srt.end());
        const float med = std::max(1e-30f, srt[(size_t)big_ / 2]), clip = 4 * med;    // a spur counts as at most four times the floor
        const int w = std::max(3, (int)std::ceil((wide_ ? 1.5 : 1.0) * sym_ / binHz_));
        double run = 0, best = 0, all = 0;
        for (float v : psd) all += std::min(v, clip);
        int bi = 0;
        for (int i = 0; i < w; i++) run += std::min(psd[(size_t)i], clip);
        for (int i = 0; i < big_; i++) {
            if (run > best) { best = run; bi = i; }
            run += (double)std::min(psd[(size_t)((i + w) % big_)], clip) - std::min(psd[(size_t)i], clip);
        }
        int n = 0;
        if (!wide_) at[n++] = dialHz;
        // the floor: without much room beside the signal the rest of the capture, not the median
        const double floor = wide_ ? (double)med : (all - best) / std::max(1, big_ - w);
        if (best / (w * floor) > std::max(1.12, 1.0 + 6.0 / std::sqrt((double)blocks * w))) {
            const double c = std::fmod(bi + w / 2.0, (double)big_), f = (c < big_ / 2.0 ? c : c - big_) * binHz_;
            if (std::fabs(std::remainder(f - dialHz, rate_)) > 0.15 * sym_) at[n++] = f;
        }
        if (wide_) at[n++] = dialHz;
        return n;
    }

    // The spectrum of the power of what is at an offset, into pow_ and sum_; the bin of spec_ it is about
    int spectrum(double centreHz, size_t blocks) {
        const size_t N = (size_t)n_;
        std::vector<float>& pow = pow_;
        pow.assign(N, 0.f);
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
        sum_.assign(N + 2 * (size_t)kPad + 1, 0.0);
        for (int i = 0; i < n_ + 2 * kPad; i++) sum_[(size_t)i + 1] = sum_[(size_t)i] + pow[(size_t)((i - kPad + n_) % n_)];
        return c;
    }

    // w bins of pow_ about bin k against the bins beside them: the noise itself is shaped by the filter
    static constexpr int kSide = 128, kPad = kSide + 32;
    double peakAt(int k, int w) const {
        const int i = k + kPad, h = w / 2, guard = h + 8;
        const auto part = [&](int from, int to) { return sum_[(size_t)to] - sum_[(size_t)from]; };
        const double beside = (part(i - guard - kSide + h, i - guard) + part(i + guard + 1, i + guard + 1 + kSide - h)) / (2 * (kSide - h));
        return part(i - h, i + h + 1) / (w * std::max(1e-30, beside));
    }

    // the strongest line, or group of bins (an oscillator with phase noise smears the line)
    template<class Skip> bool line(double centreHz, size_t blocks, double sigma, double dialHz, Skip&& skip, Line& out) {
        const int c = spectrum(centreHz, blocks);
        const std::vector<float>& pow = pow_;
        double top = 1;
        bool found = false;
        for (int w : {1, 5, 13, 33}) {
            if (w > 1 && w * lineBinHz() > 0.4 * sym_) break;
            const double dof = (double)blocks * (w == 1 ? 1 : w / 2.0);
            const double root = 1 - 1 / (9 * dof) + sigma / (3 * std::sqrt(dof)), thr = root * root * root + (w == 1 ? 0 : 0.1);
            for (int k = 0; k < n_; k++) {
                const double peak = peakAt(k, w);
                if (!(peak > top * thr)) continue;
                double at = k < n_ / 2 ? k : k - n_;
                if (w == 1) {
                    const double l = pow[(size_t)((k + n_ - 1) % n_)], m = pow[(size_t)k], r = pow[(size_t)((k + 1) % n_)], d = l - 2 * m + r;
                    if (d < -1e-20) at += std::max(-0.5, std::min(0.5, 0.5 * (l - r) / d));
                }
                const double hz = std::remainder(c * binHz_ - dialHz, rate_) + at * lineBinHz();
                if (skip(hz, (w / 2 + 4) * lineBinHz())) continue;
                top = peak / thr; out.hz = hz; out.peak = peak; out.width = w; found = true;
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
    std::vector<float> winIn_, win_, filt_, pow_;
    std::vector<double> sum_;
    std::vector<cf32> spec_;
};

} // namespace dect2::goes
