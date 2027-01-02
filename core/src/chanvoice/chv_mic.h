// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The wireless microphones of one capture brought to baseband through one shared transform (chv_mic.cpp).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/resampler.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {
namespace chv {

// Overlap-save: the span is transformed once, every microphone takes the bins around it back to a rate of 290 to 580 kHz, and a resampler
// brings those to the output rate. What a microphone gets does not depend on the others: they come and go while the bank runs.
class MicBank {
public:
    class Tap {   // one microphone
    public:
        double shiftHz() const { return hz_; }
    private:
        friend class MicBank;
        double hz_ = 0;
        int64_t kc_ = 0;                // the bin nearest to it
        double turns_ = 0;              // the mixer's phase at the first output of the next segment, in turns
        std::vector<float> tr_, ti_;    // the mixer for the rest of the offset, over the outputs of one segment
        RationalResampler rs_;
    };

    // false: no bank for this rate (too low to gain anything, or no exact ratio to the output rate)
    bool configure(double inRate, double outRate, double occupiedHz);
    bool usable() const { return usable_; }
    // the span starts anew
    void stop() { running_ = false; pend_.clear(); }
    // A microphone at hz. past: the span up to now (what process() has been given, its last n samples), whose output is appended to out.
    // nullptr when the bank is not usable.
    std::unique_ptr<Tap> open(double hz, const cf32* past, size_t n, std::vector<cf32>& out);
    // the mixer moves, its phase goes on
    void setShift(Tap& t, double hz) const;
    // the span's centre moved up by hz between two calls of process(): the carriers sit that much lower from the next sample on
    void retune(double hz, const std::vector<Tap*>& taps);
    // appends what the samples give for taps[i] to *outs[i]
    void process(const cf32* x, size_t n, const std::vector<Tap*>& taps, const std::vector<std::vector<cf32>*>& outs);

private:
    void transform(const cf32* seg);
    void take(Tap& t, std::vector<cf32>& out);
    bool usable_ = false, running_ = false;
    double inRate_ = 0, outRate_ = 0, occupied_ = 0, midRate_ = 0;
    int m_ = 0, lm_ = 0, lap_ = 0, hop_ = 0;   // the transform, the overlap of two segments, what each one adds
    int dec_ = 1, mc_ = 0, lc_ = 0;            // the decimation and the small transform
    std::vector<float> resp_;                  // the low-pass on the mc_ bins around a microphone, in transform order
    std::vector<float> xr_, xi_, re_, im_;
    std::vector<cf32> pend_, mid_;             // from the first sample of the next segment on; one segment's outputs before the resampler
    RationalResampler proto_;
};

} // namespace chv
} // namespace dect2
