// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Keeps one channel of a capture at the capture's own sample rate ("Only the tuned channel", #1061): a linear-phase band-pass (Kaiser, 85 dB)
// by fast convolution. Every other signal goes; in its place comes noise at the capture's own noise floor, because the receivers measure
// their floor over the whole capture: behind a bare filter a carrier 60 dB down would stand as far over the (equally filtered) noise as before.
// A narrow edge at a high rate is made in two steps: the wide transform hands a slower band around the channel to a second filter and takes it
// back, so the cost stays that of one pair of small transforms. Samples leave in blocks with a constant delay; how the input is cut changes nothing.
#pragma once
#include "dect2/dsp/fftutil.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {

// The convolution with one transform size: pass band lo..hi Hz, 85 dB down from transHz beyond it
class BandKeeper {
public:
    void configure(double rateHz, double loHz, double hiHz, double transHz, int log2n, int taps);
    void inner(std::unique_ptr<BandKeeper> f, int log2k, int centreBin);   // the two-step form: a band of 2^log2k bins goes through f
    void reset();
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends
    double delaySamples() const;

private:
    void block(std::vector<cf32>& out);
    void measureFloor();
    int log2n_ = 0, n_ = 0, hop_ = 0, taps_ = 0;
    int lo_ = 0, hi_ = 0;                          // the bins with a response (they wrap at the ends of the transform)
    std::vector<float> hRe_, hIm_, fill_;          // over lo_..hi_: the response, and the noise's share (all of it elsewhere)
    std::vector<float> re_, im_, fRe_, fIm_, tailRe_, tailIm_;   // re_/im_: the end of the last block (tail) and the new samples, then the transform
    size_t have_ = 0;
    double floor_ = 0; bool ownFloor_ = true; int every_ = 1, wait_ = 0, warm_ = 0;
    uint32_t rnd_ = 1;
    // the two-step form
    std::unique_ptr<BandKeeper> in_;
    int log2k_ = 0, k_ = 0, k0_ = 0;
    std::vector<cf32> low_, lowOut_, lowBuf_; size_t lowPos_ = 0;
    std::vector<float> kRe_, kIm_;
};

class TunedChannel {
public:
    // The channel loHz..hiHz about the capture's centre, transHz: how far outside it the stop band begins (widened when the rate needs it).
    // Called with the same figures it does nothing.
    void configure(double rateHz, double loHz, double hiHz, double transHz);
    bool passesAll() const { return all_; }        // the channel fills the capture: nothing to take out, process() copies
    void reset();                                  // forgets the samples (a retune, the switch)
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends the samples that are ready
    double transitionHz() const { return trans_; }
    double delaySamples() const { return all_ ? 0 : f_.delaySamples(); }

private:
    BandKeeper f_;
    double rate_ = 0, lo_ = 0, hi_ = 0, want_ = 0, trans_ = 0;
    bool all_ = true;
};

} // namespace dect2
