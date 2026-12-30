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

class Front {
public:
    static constexpr size_t kIn = 4096;        // process() takes this many samples at a time (at most)
    void configure(double fs, double centerHz);
    void setCenter(double hz) { mix_.setFrequency(hz); }
    void reset();                              // forgets the signal; searching
    void setTracking(bool on);                 // on: the frames are followed, a slow loop; off: searching, a fast one
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends symbols
private:
    void setLoop(double bnT);
    void symbols(std::vector<cf32>& out);
    dvbs::MixDc mix_;
    std::vector<dvbs::Halfband> hb_;
    std::vector<dvbs::SplitBuf> stage_;
    std::vector<cf32> clean_;
    std::vector<float> bank_;                  // kPhases rows of taps_
    int taps_ = 24;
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
