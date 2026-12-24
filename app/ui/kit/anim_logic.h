// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The arithmetic of the interface's movement (anim.h): a value that glides toward its target and a 0..1 progress at a constant pace, both
// by the frame's real duration so they look the same at 15, 30 or 120 frames a second. No ImGui here: tests/app/test_anim_logic.cpp.
#pragma once
#include <algorithm>
#include <cmath>

namespace animlogic {

// one frame's duration as the movement sees it: a long idle frame before the first moving one (the loop sleeps up to half a second when
// nothing moves) would otherwise finish the movement in one step
inline float frameDt(float dt) { return std::min(std::max(dt, 0.f), 1.f / 30.f); }

// exponential approach: after tau seconds 63 % of the way, after 3 tau 95 %. Lands exactly on the target once within eps of it.
inline float glideStep(float cur, float target, float dt, float tau, float eps) {
    if (!(tau > 0.f) || !(dt > 0.f) || !std::isfinite(cur)) return target;
    const float v = cur + (target - cur) * (1.f - std::exp(-dt / tau));
    return std::fabs(target - v) <= eps ? target : v;
}

// a progress toward target (0 or 1) that takes `seconds` for the whole way
inline float paceStep(float cur, float target, float dt, float seconds) {
    const float d = seconds > 0.f ? dt / seconds : 1.f;
    return target > cur ? std::min(target, cur + d) : std::max(target, cur - d);
}

// fast at first, settling at the end: 1 - (1 - t)^3
inline float easeOut(float t) {
    t = std::min(1.f, std::max(0.f, t));
    const float u = 1.f - t;
    return 1.f - u * u * u;
}

// One digit of a readout: the old one moves out while the new one moves in (t: 0 .. 1). A digit that changes again while it still moves, or
// right after (the wheel held, a scan), is simply the new one: a readout that counts fast stays readable.
struct Roll {
    static constexpr float kSeconds = 0.13f, kQuiet = 0.12f;
    char cur = 0, from = 0;
    float t = 1.f, since = 1.f;   // since: seconds since the last change
    void step(char c, float dt, bool move) {
        since = std::min(1.f, since + std::max(0.f, dt));
        if (c != cur) {
            const bool calm = move && cur != 0 && t >= 1.f && since > kQuiet;
            from = cur; cur = c; since = 0.f;
            t = calm ? 0.f : 1.f;
        } else if (t < 1.f) t = move ? std::min(1.f, t + frameDt(dt) / kSeconds) : 1.f;
    }
};

}   // namespace animlogic
