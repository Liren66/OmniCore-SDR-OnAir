// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sharp waterfall row: a transform longer than a row (thin carriers, but a burst smeared over every row its window touches) and
// short transforms of the same moment (the opposite), merged per display column.
//
// The merge. Both are power densities with unit-rms windows, so noise and any steady signal read the same power in the same band from
// both. For each short bin j (it covers m = N / nS long bins) the power around it is compared, S (short, of the row's own time only)
// against L (long, summed over the same band):
//   - S about equal to L: what the long transform shows is there now. The row keeps the long transform's levels as they are.
//   - S well below L: the long transform shows a burst that was on the air at another time. Its levels are lowered by S / L, which puts
//     the noise back where it belongs and keeps the fine shape (noise grain, a steady carrier in the same band).
//   - S well above L: a burst is on now and the long transform dilutes it. The row shows at least the short density.
// "Well" is past what noise and the short window's shape explain (kDimFrom, kRaiseFrom), reached over a ramp. A plain minimum or geometric
// mean was not used: a weak carrier has N / nS times (often 10 to 20 dB) less contrast in the short transform and would fade by that
// much, or half of it in dB. Here it is untouched, because its band holds the same power in both.
//
// It only runs where the long transform is longer than a row (long full-band sizes, low sample rates, the zoom spectrum). A shorter one
// already puts a burst into one row, and nothing is computed.
#pragma once
#include "dect2/common/ring.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2::sharp {

constexpr float kDimFrom = 4.f, kDimFull = 7.f;       // dB S is under L: nothing below the first, all of it from the second
constexpr float kRaiseFrom = 6.f, kRaiseFull = 7.f;   // dB S is over the most the long spectrum explains
constexpr float kNoLevel = -1000.f;
constexpr size_t kMaxShort = 2048;   // it stays in the fast cache, and the cost of a wide capture stays low

// What a frame carries beside its own (unchanged) levels: one value per short bin, DC-centred. Empty: the row is the frame as it is.
struct Row {
    std::vector<float> dimDb;     // added to the long levels (<= 0)
    std::vector<float> levelDb;   // the least level (dB per long bin), kNoLevel where the short transform adds nothing
    bool empty() const { return dimDb.empty(); }
    void clear() { dimDb.clear(); levelDb.clear(); }
};

// The merged row from n long levels (dB, DC-centred) into out. dim false: only the raising part (a frame was missed on the way to the
// screen, so the moment of a burst may be lost: nothing is lowered, the burst stays as the long transform shows it).
void apply(const Row& r, const float* longDb, size_t n, float* out, float offsetDb = 0.f, bool dim = true);

// The two power sums (FFT order: DC first) of one frame into the row's values. longInv, shortInv: the factors to dBFS power per bin.
// raise false: only the lowering (short transforms with a rectangular window: its side lobes would pass for bursts).
void merge(const float* longPow, size_t n, float longInv, const float* shortPow, size_t nS, float shortInv, Row& out, bool raise = true);

// The short transforms of one analyser, run on its feeding thread over the ring of its latest n samples.
class ShortSide {
public:
    // n: the long transform; hop: samples from one long transform to the next; fs: the rate of the samples. Off when a row holds it.
    // pos: the samples put into the ring so far.
    void setup(size_t n, double hop, double fs, uint64_t pos = 0);
    void stop() { *this = ShortSide(); }
    bool on() const { return nS_ > 0; }
    size_t maxRun() const { return n_ / 8; }   // samples put into the ring between two run() calls, at most
    // ring: n samples, the one before absolute position pos newest. The transforms are of the time around the middle of the long window,
    // one hop wide, without gaps from one long transform to the next.
    void run(const cf32* ring, uint64_t pos);
    // moves the power summed since the last call into sum (nS values) and count
    void flush(std::vector<float>& sum, size_t& count, bool& raise);
private:
    size_t n_ = 0, nS_ = 0, count_ = 0;
    int log2_ = 0;
    bool flat_ = false;   // a wide capture (over 4 Msps): back to back, rectangular, half the transforms and still every sample counted
    uint64_t delay_ = 0, next_ = 0, step_ = 0;
    std::vector<float> win_, re_, im_, acc_;
};

}  // namespace dect2::sharp
