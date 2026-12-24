// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Helpers for the engine tests: let the synthetic source play as fast as the receiver takes samples, and count the signal instead of the wall clock.
// (A real radio cannot be hurried, so the source normally plays at the radio's speed. The tests that check what the receiver decodes, not that it
// keeps up in real time, do not need that: the source waits for a slow receiver, so no sample is lost however slow the machine is.)
#pragma once
#include "engine.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>

namespace dect2 {
namespace enginetest {

// Speed of the synthetic source relative to a radio. Fast, but not unlimited: when the receiver is never idle the engine publishes a report only about
// every 250 ms of wall time, which is pace x 0.25 s of signal. So the faster the source, the coarser the clock of the reports: a test that checks
// "locked within N seconds" picks a pace for which that step is well below N.
constexpr double kFastPace = 4.0;

// Seconds of signal the engine's analysis thread has processed since the engine was created (the engine's own diagnostics; the counter is not
// atomic, a torn read of a double does not happen on the machines OnAir runs on)
inline double signalSecs(const Engine& e) {
    double rx = 0, sig = 0;
    sscanf(e.loadProfile().c_str(), "analysis thread: receiver %lf s for %lf s of signal", &rx, &sig);
    return sig;
}

// Polls pred() every 2 ms until it is true or `timeoutSecs` of wall time have gone; returns pred() (a guard against a hang, not a clock the checks use)
template <class P>
bool waitFor(double timeoutSecs, P pred) {
    const auto t0 = std::chrono::steady_clock::now();
    for (;;) {
        if (pred()) return true;
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > timeoutSecs) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

// How long an engine test plays: on() is true until the receiver has had `secs` of signal, `reports` reports were taken and the last two of them are of
// the time after that (a report can be older than the signal count). Never longer than `wall` seconds of the clock (`secs` without it), which is what these tests used to wait:
// with DECT2_NOPACE the signal plays many times faster than a radio, and the rest of the wait only decoded it over again.
class SignalClock {
public:
    SignalClock(const Engine& e, double secs, int reports = 21, double wall = 0) : e_(e), secs_(secs), wall_(wall > 0 ? wall : secs), need_(reports), t0_(std::chrono::steady_clock::now()), sig0_(signalSecs(e)) {}
    // seq: the number of the last report the loop took
    bool on(uint64_t seq) {
        if (seq != last_) { last_ = seq; taken_++; }
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count() >= wall_) return false;
        if (after_ < 0) { if (signalSecs(e_) - sig0_ < secs_) return true; after_ = taken_; }
        return taken_ < std::max(need_, after_ + 2);
    }
    // seconds of signal played since the clock was made
    double signal() const { return signalSecs(e_) - sig0_; }
private:
    const Engine& e_;
    double secs_, wall_;
    int need_, taken_ = 0, after_ = -1;
    std::chrono::steady_clock::time_point t0_;
    double sig0_;
    uint64_t last_ = 0;
};

} // namespace enginetest
} // namespace dect2
