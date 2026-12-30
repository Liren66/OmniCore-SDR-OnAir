// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// When may the window be drawn? A Windows Remote Desktop disconnect (or a screen lock) takes the display away under the running
// program; some GL drivers (Intel ig75icd64) then fault inside a draw or swap call (#783). Polling "can the input desktop be opened"
// a few times a second is not enough: the disconnect lands between two polls, mid-frame. So the session events (WM_WTSSESSION_CHANGE,
// WM_DISPLAYCHANGE, delivered on their own thread) close the gate at once, the probe is asked again right before drawing, and after the
// display is back drawing waits a moment for the driver to settle. A session that moved to another display (a disconnect or a connect, not
// a lock) is also remembered until the graphics layer has looked after its context: the old one faults on its first draw. Pure logic, no Windows calls: tested in tests/app/test_session_gate.cpp.
#pragma once
#include <mutex>

namespace sessgate {

// Away / Back: lock and unlock; Disconnect / Connect: the session left its display or got one; DisplayChange: the display mode changed
enum class Event { Away, Back, Disconnect, Connect, DisplayChange };

class Gate {
public:
    static constexpr double kSettle = 1.5;   // seconds to wait after the display came back or changed before the first draw

    void event(Event e, double now) {
        std::lock_guard<std::mutex> lk(mu_);
        if (e == Event::Disconnect || e == Event::Connect) moved_ = true;
        switch (e) {
        case Event::Disconnect:
        case Event::Away:          eventAway_ = true; break;
        case Event::Connect:
        case Event::Back:          if (eventAway_) holdUntil_ = now + kSettle; eventAway_ = false; break;
        case Event::DisplayChange: holdUntil_ = now + kSettle; break;
        }
    }
    // the answer of the system's own check (can the input desktop be opened); a closed-to-open change starts the settle wait
    void probe(bool available, double now) {
        std::lock_guard<std::mutex> lk(mu_);
        if (available && probeAway_) holdUntil_ = now + kSettle;
        probeAway_ = !available;
    }
    bool away(double now) const {
        std::lock_guard<std::mutex> lk(mu_);
        return eventAway_ || probeAway_ || now < holdUntil_;
    }

    // the session changed its display since the last settled(): what the graphics context holds may be gone
    bool moved() const { std::lock_guard<std::mutex> lk(mu_); return moved_; }
    void settled() { std::lock_guard<std::mutex> lk(mu_); moved_ = false; }
    // the graphics layer could not get a working context yet: still nothing may be drawn
    void unsettled() { std::lock_guard<std::mutex> lk(mu_); moved_ = true; }

private:
    mutable std::mutex mu_;
    bool eventAway_ = false, probeAway_ = false, moved_ = false;
    double holdUntil_ = -1e18;
};

}   // namespace sessgate
