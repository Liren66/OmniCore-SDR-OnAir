// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The MF/HF DSC channels of a wide capture, all at once: nearby channels (one band) share a decimating filter, then each channel has a
// small resampler to 24 kHz and the usual FSK slicer and decoders. There is no full-rate mixer per channel.
#pragma once
#include "dect2/marine/marine_dsc.h"
#include "dect2/marine/marine_dsp.h"
#include <functional>
#include <memory>
#include <vector>

namespace dect2 {
namespace marine {

class DscBank {
public:
    struct Channel {
        double hz = 0;                  // the carrier
        double searchHz = 600;          // how far the FSK pair may sit from it
        Spectrum spec;
        FskSlicer fsk;
        DscDecoder dec[2] = {DscDecoder(false, false), DscDecoder(true, false)};
        Spectrum::Fsk info;
        float peakDb = 0;               // the FSK level of the last moments (says which of two neighbours a call was on)
        // the mixer and the resampler from the group's rate to 24 kHz
        double phase = 0, step = 0, pos = 0;
        std::vector<cf32> buf;
        bool locked() const { return dec[0].locked() || dec[1].locked(); }
    };
    using CallCb = std::function<void(const Channel&, const DscCall&)>;

    // centreHz: the frequency at 0 Hz of the input; hz: the channels, all inside the capture; dialHz: the carrier decoded outside the bank
    void configure(double inputRate, double centreHz, const std::vector<double>& hz, double dialHz, CallCb cb);
    void clear();
    bool empty() const { return channels_.empty(); }
    void feed(const cf32* x, size_t n);
    const std::vector<std::unique_ptr<Channel>>& channels() const { return channels_; }
    size_t groups() const { return groups_.size(); }

private:
    struct Group {
        std::vector<float> a, b;        // the filter folded about its middle: h cos and h sin, each written twice (dsp/fir_dot.h)
        double w = 0, phase = 0;        // the group's centre, radians per input sample, and the output oscillator
        std::vector<cf32> out;
        size_t first = 0, last = 0;     // its channels
    };
    void stage1(const cf32* x, size_t n);
    void stage2(Channel& c, const std::vector<cf32>& in);

    int dec_ = 1, len_ = 0;             // input decimation and filter length (even)
    double rate2_ = 0;                  // the rate after it
    std::vector<Group> groups_;
    std::vector<std::unique_ptr<Channel>> channels_;
    std::vector<cf32> hist_, sum_, dif_, mixed_, base_;
    std::vector<float> table_;          // the resampler's taps, (kPhases + 1) x kTaps, each tap twice
    CallCb cb_;
};

} // namespace marine
} // namespace dect2
