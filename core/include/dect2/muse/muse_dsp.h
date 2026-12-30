// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE front end: FM demodulator (complex samples to frequency) and line / frame synchroniser (frequency to 480-sample lines).
// The channel filter (receive root raised cosine) is not run over the samples: a bank of its taps for every 1/256 of a sample gives the
// levels at the instants that are wanted, one per transmitted sample and a few around each sync.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2::muse {

// Root raised cosine of the channel (roll-off 0.1): impulse response, t in symbols, unit area
double rrcPulse(double t);

// The front end counts in blocks and takes any part of one that is a multiple of kFrontStep. What it decides, it decides at the end of a
// block, so that nothing depends on the caller's sizes.
constexpr int kFrontBlock = 4096, kFrontStep = 16;

class FmDemod {
public:
    void configure(double sampleRate, double deviationHz, double offsetHz);   // restarts
    void setOffset(double hz);
    void restart();                                       // after a gap in the samples
    // The samples [from, from + n) of a block, in order, to n levels less 128, not yet filtered. A sample that is not a number or beyond 1e6
    // counts as zero.
    void run(const cf32* x, int from, int n, float* out);

    static constexpr int kSide = 20;   // the band filter has 2 * kSide + 1 taps

private:
    double fs_ = 32e6, perHz_ = 0;
    float scale_ = 1, base_ = 0, taps_[kSide + 1] = {};
    bool mix_ = false;
    std::vector<float> wr_, wi_;       // the mixer: one block holds a whole number of turns
    std::vector<float> i_, q_, fi_, fq_;   // with the samples in front of the block
};

// The receive filter, with the droop of the sample-to-sample phase difference (sinc(f/fs)) taken out
class RxBank {
public:
    static constexpr int kPhases = 256;
    void design(double sampleRate);
    int half() const { return taps_ / 2; }   // samples needed on either side of an instant
    // out[k] = the filtered value at sample position (at + k * step) / 2^32 of x
    void run(const float* x, int64_t at, int64_t step, int n, float* out) const;

private:
    double fs_ = 0;
    int taps_ = 0;
    std::vector<float> h_;
};

class LineSync {
public:
    void configure(double sampleRate);   // restarts
    void reset();                        // forgets the signal, keeps the counters at zero
    void restart(int64_t gap);           // after so many missing samples, while not locked
    void feed(const float* x, size_t n);
    void endBlock();                     // drops what is not needed any more; its place decides the rounding of the positions

    std::function<void(const float* frame)> onFrame;   // kFrameSamples levels, from row 0
    std::function<void()> onLoss;

    bool locked() const { return locked_; }
    // The last search window held no line sync, and nothing is being followed
    bool searchedInVain() const { return !locked_ && vain_; }
    uint64_t lines() const { return lines_; }
    uint64_t missed() const { return missed_; }
    uint64_t locks() const { return locks_; }
    uint64_t reanchors() const { return reanchors_; }
    double periodErrorPpm() const;

private:
    struct Edge { float gain = 0, residual = 1e9f, mid = 0; };
    void look(double t);                 // filters the samples around a sync for at(), measure() and refine()
    float at(double t) const;
    Edge measure(double t) const;
    double refine(double t, Edge& e) const;
    bool acquire();
    bool track();
    bool atPulse() const;
    void putLine(double from, double to);

    RxBank bank_;
    std::vector<float> buf_;             // levels less 128, not filtered
    std::vector<float> near_, grid_;
    int64_t nearFrom_ = 0;
    int reach_ = 0;
    double sps_ = 32e6 / 16.2e6, nominal_ = 0, period_ = 0, pos_ = 0;
    bool locked_ = false, vain_ = false, curClear_ = false, frameStarted_ = false;
    int curSign_ = 1, row_ = -1, consecutive_ = 0, windowLines_ = 0, windowMissed_ = 0;
    int sincePulse_ = 0;                 // lines
    bool pulseSeen_ = false;             // since the lock
    float curGain_ = 0, prevGain_ = 0;   // of the last two syncs
    int barred_ = 0;                     // search windows that leave out the place of a lock without a pulse
    double barredPos_ = 0, barredPeriod_ = 1;
    uint64_t lines_ = 0, missed_ = 0, locks_ = 0, reanchors_ = 0;
    std::vector<float> frame_, line_, prev_[2];
};

} // namespace dect2::muse
