// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A source that delivers its samples unevenly (SimTX: small blocks in quick succession, a gap, then a large one) holds a BurstyInput while it is
// open. The receivers' sound (AudioOut::setReceiveRole) then starts with more audio queued and lets more pile up before it catches up. Without
// such a source nothing changes. BurstMeter measures how uneven the delivery is.
#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>

namespace dect2 {

class BurstyInput {
public:
    static constexpr int kStartMs = 400;     // queued before playback starts, also after an underrun
    static constexpr int kCatchUpMs = 1500;  // more than this queued: the sound has fallen behind and is thrown away
    BurstyInput() { open_().fetch_add(1); }
    ~BurstyInput() { open_().fetch_sub(1); }
    BurstyInput(const BurstyInput&) = delete;
    BurstyInput& operator=(const BurstyInput&) = delete;
    static bool active() { return open_().load(std::memory_order_relaxed) > 0; }

private:
    static std::atomic<int>& open_() { static std::atomic<int> n{0}; return n; }
};

// Fed with each block's arrival time. needMs() is the audio that must be queued for playback never to run dry: how far the arrivals swing
// between ahead of and behind the sample clock.
class BurstMeter {
public:
    void add(double tSec, size_t samples, double rate) {
        if (samples == 0 || rate <= 0) return;
        if (blocks_ == 0) { t0_ = tSec; minN_ = maxN_ = samples; }
        else gap_ = std::max(gap_, tSec - last_);
        const double behind = (tSec - t0_) - secs_;   // just before this block is added: the emptiest moment
        // the first block only sets the start, the queue then holds what came so far
        if (blocks_ > 0) { need_ = std::max(need_, behind - best_); }
        secs_ += samples / rate;
        best_ = blocks_ == 0 ? -secs_ : std::min(best_, (tSec - t0_) - secs_);
        last_ = tSec;
        minN_ = std::min(minN_, samples); maxN_ = std::max(maxN_, samples);
        blocks_++;
    }
    void reset() { *this = BurstMeter{}; }
    size_t blocks() const { return blocks_; }
    double seconds() const { return blocks_ ? last_ - t0_ : 0; }
    double longestGapMs() const { return gap_ * 1e3; }
    double needMs() const { return need_ * 1e3; }
    size_t smallest() const { return minN_; }
    size_t largest() const { return maxN_; }

private:
    size_t blocks_ = 0, minN_ = 0, maxN_ = 0;
    double t0_ = 0, last_ = 0, secs_ = 0, gap_ = 0, need_ = 0, best_ = 0;
};

} // namespace dect2
