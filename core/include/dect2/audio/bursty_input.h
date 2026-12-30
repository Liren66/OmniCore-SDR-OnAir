// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A source that delivers its samples unevenly (SimTX: small blocks in quick succession, a gap, then a large one) holds a BurstyInput while it is
// open. The receivers' sound (AudioOut::setReceiveRole) then starts with more audio queued and lets more pile up before it catches up. Without
// such a source nothing changes. BurstMeter measures how uneven the delivery is, and NetPace makes the sound of a radio on the network (SpyServer,
// rtl_tcp, SDR++ server, OpenWebRX, KiwiSDR: #1074) wait for as much as its link needs.
#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <mutex>
#include <vector>

namespace dect2 {

class BurstyInput {
public:
    static constexpr int kStartMs = 400;     // queued before playback starts, also after an underrun
    static constexpr int kCatchUpMs = 1500;  // more than this queued: the sound has fallen behind and is thrown away
    static constexpr int kMaxStartMs = 1500; // a source that asks for more (needs()) gets this
    BurstyInput() { change_(this, kStartMs); }
    ~BurstyInput() { change_(this, 0); }
    BurstyInput(const BurstyInput&) = delete;
    BurstyInput& operator=(const BurstyInput&) = delete;
    static bool active() { return startMs() > 0; }
    // what to queue before playback starts now: the most any open source asks for, 0 without one
    static int startMs() { return level_().load(std::memory_order_relaxed); }
    static int catchUpMs() { return std::max((int)kCatchUpMs, startMs() + (kCatchUpMs - kStartMs)); }
    // this source's own measure of how much must be queued (BurstMeter::needMs)
    void needs(double ms) { change_(this, std::clamp((int)ms, (int)kStartMs, (int)kMaxStartMs)); }

private:
    static std::atomic<int>& level_() { static std::atomic<int> n{0}; return n; }
    static void change_(const BurstyInput* who, int ms) {   // 0: closed
        static std::mutex mu;
        static std::vector<std::pair<const BurstyInput*, int>> all;
        std::lock_guard<std::mutex> lk(mu);
        std::erase_if(all, [who](const auto& p) { return p.first == who; });
        if (ms > 0) all.emplace_back(who, ms);
        int top = 0;
        for (const auto& p : all) top = std::max(top, p.second);
        level_().store(top, std::memory_order_relaxed);
    }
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

// Held by a network radio while it is open and fed with every block. The level follows the worst of the last one to two minutes with half as much again
// for the next hiccup, so a quiet link stays at BurstyInput::kStartMs and one that stalls gets more. In windows: over a long time the server's
// clock and this computer's drift apart, which is not unevenness.
class NetPace {
public:
    static constexpr double kWindowSec = 60, kAwaySec = 2;
    void add(double tSec, size_t samples, double rate) {
        if (meter_.blocks() && tSec - last_ > kAwaySec) meter_.reset();   // the link was down or the radio retuned: no measure of its evenness
        last_ = tSec;
        meter_.add(tSec, samples, rate);
        const double need = std::max(before_, meter_.needMs() * 1.5);
        if (need > level_ + 50 || need < level_ - 50) { level_ = need; hold_.needs(need); }
        if (meter_.seconds() >= kWindowSec) { before_ = meter_.needMs() * 1.5; meter_.reset(); }
    }

private:
    BurstyInput hold_;
    BurstMeter meter_;
    double last_ = 0, before_ = 0, level_ = 0;
};

} // namespace dect2
