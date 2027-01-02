// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-S receiver front end: input samples at any rate -> one matched filter output per symbol, unit mean power, timing recovered. The
// matched filter runs on the input samples themselves, only at the instants that are wanted: the symbols, and half way between them where
// the timing detector (Gardner) looks. While searching it looks at every symbol; once the frames are followed the loop is so slow that
// eight symbols of every 32 are enough. Internal to isdbs_*.cpp.
#pragma once
#include "../dvbs/dvbs_dsp.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace isdbs {

// The first pass over the samples: those that are no signal (beyond 1e6 or not a number) become zeros, the mean goes (the DC spike of a
// radio), the carrier is turned back by the offset, and re and im go to arrays of their own.
class MixIn {
public:
    void configure(double fs, double hz) { fs_ = fs; setFrequency(hz); reset(); }
    void setFrequency(double hz);
    void reset() { phase_ = 0; dcRe_ = dcIm_ = 0; started_ = false; }
    void process(const cf32* x, size_t n, dvbs::SplitBuf& out);   // appends; n a multiple of eight
private:
    static constexpr int kLen = 64;                       // one phase and one mean for a block, the turns within it from a table
    static constexpr float kMean = (float)kLen / 131072.f;
    double fs_ = 1, step_ = 0, phase_ = 0;
    float dcRe_ = 0, dcIm_ = 0;
    bool started_ = false;
    float tc_[kLen] = {}, ts_[kLen] = {};
};

class Front {
public:
    static constexpr size_t kIn = 4096;        // process() takes this many samples, never another number: the vector code wants whole eights
    static_assert(kIn % 8 == 0);
    void configure(double fs, double centerHz);
    void setCenter(double hz) { mix_.setFrequency(hz); }
    void reset();                              // forgets the signal; searching
    void setTracking(bool on);                 // on: the frames are followed, a slow loop; off: searching, a fast one
    void process(const cf32* x, std::vector<cf32>& out);   // kIn samples; appends symbols
    // The matched filter, for the tests: tap i of row p counts for i - (count / 2 - 1) - p / phases samples after the instant wanted.
    struct Matched { const float* taps; int phases, count, row; double sps; };
    Matched matched() const;
private:
    void setLoop(double bnT);
    void symbols(std::vector<cf32>& out);
    template <int NV> void symbolsOf(std::vector<cf32>& out);
    MixIn mix_;
    std::vector<dvbs::Halfband> hb_;
    std::vector<dvbs::SplitBuf> stage_;
    std::vector<float> bank_;                  // kPhases rows of taps_, and zeros up to a multiple of eight
    int taps_ = 16, fours_ = 4;
    double sps_ = 1.66;                        // samples per symbol
    dvbs::SplitBuf buf_;
    double t_ = 0;                             // the next symbol's position in buf_
    double integ_ = 0, corr_ = 0, kp_ = 0, ki_ = 0;
    float prevRe_ = 0, prevIm_ = 0;
    float power_ = 0;
    uint64_t count_ = 0;                       // symbols since the reset
    bool tracking_ = false;
    int dense_ = 0;                            // tracking: symbols still to go with the detector on every symbol
    int middle_ = 0;                           // ... and after them with the middle loop bandwidth
};

// out[i] = in[i] * exp(-j (phase + i step)), n symbols
void rotate(const cf32* in, size_t n, double phase, double step, cf32* out);

}  // namespace isdbs
}  // namespace dect2
