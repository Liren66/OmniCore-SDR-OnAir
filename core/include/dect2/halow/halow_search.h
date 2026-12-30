// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow (802.11ah) preamble search of all channels at once: one filter bank with 0.5 MHz bins cuts the whole capture up, and a channel is the sum of its
// bins. Every S1G short training field repeats after 8 us, which is a whole number of cycles of every bin's centre and of every channel's, so the lag
// products of the bins add up to the lag product of the channel. The search only says where a receive chain (halow_chain.h) has to look.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/exact_resampler.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2::halow {

class HalowSearch {
public:
    struct Span { int64_t from, to; };   // input samples since configure()
    void configure(double inRate);       // forgets the channels
    int add(double hz, int w);           // a channel of width w (halow_phy.h) centred on a multiple of 0.5 MHz; returns its index
    void feed(const cf32* x, size_t n);  // finite samples
    const std::vector<Span>& spans(int ch) const { return ch_[(size_t)ch].found; }   // what the last feed() found: the stretches that may hold a preamble, in order
    int bins() const { return M_; }
    int channelEnd(int ch) const { return ch_[(size_t)ch].lo + ch_[(size_t)ch].bins; }   // one past its last bin: at most bins()
private:
    struct Chan {
        int lo = 0, bins = 0;            // first bin, count of bins
        float thr = 0, change = 0;       // thresholds on the correlation and on its change
        int run = 0;                     // hops in a row that answered
        int64_t before = 0, after = 0;   // the stretch around a hop that answers, in hops
        std::vector<Span> found;
    };
    void block(int hops);
    void addSpan(Chan& c, int64_t hop);
    double rate_ = 0, gridRate_ = 0;
    int M_ = 0;                          // bins, and input samples of a hop
    ExactResampler rs_;
    std::vector<cf32> rsOut_;
    std::vector<float> in_;              // the input as M rows of hops (real, imaginary), history first
    int hops_ = 0, fill_ = 0;            // whole hops waiting, samples of the hop being filled
    int64_t hop_ = 0;                    // hops done
    std::vector<float> h_, tw_, pre_;    // prototype filter, DFT twiddles, half-bin shift
    std::vector<float> bin_, rows_, norm_, tmp_;   // per bin: its samples, its lag products and their window sums (each after its history), its correlation
    std::vector<Chan> ch_;
};

// Mixer: out = x turned by -cycles per sample. The phase comes from the sample number n0 (not negative), so the blocks do not matter; out may be x.
class Turner {
public:
    static constexpr int kTurn = 64;
    void set(double cycles);
    void run(const cf32* x, size_t n, int64_t n0, cf32* out) const;
private:
    double cycles_ = 0;
    float tab_[2 * kTurn] = {};
};
// Copies the samples; one that is not a finite number, or that no receiver delivers, becomes zero. Returns their power.
double cleanCopy(const cf32* x, size_t n, cf32* out);
// |sum of x conj(L)| over a training symbol: x and L as planar rows, N a multiple of 8
float trainMatch(const float* xr, const float* xi, const float* lr, const float* li, int N);

} // namespace dect2::halow
