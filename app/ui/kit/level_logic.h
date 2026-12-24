// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Pure rules of the level bar (kit::levelBar): how the bar follows its value, the held peak, the clip lamp, and how a width is cut into
// segments. No ImGui, so tests/app/test_level_logic.cpp covers them.
#pragma once
#include <algorithm>
#include <cmath>

namespace level {

inline float clamp01(float v) { return std::isfinite(v) ? std::min(1.f, std::max(0.f, v)) : 0.f; }

// The bar jumps up quickly and comes down slower, as a programme meter does, so a short burst is seen; the peak marker stays where the
// value was highest for kHold seconds, then sinks. A clip lights the last segment for kClipHold seconds.
struct Follow {
    static constexpr float kAttack = 0.03f, kRelease = 0.16f;     // time constants, seconds
    static constexpr float kHold = 1.2f, kFall = 0.5f;            // the peak marker: hold, then parts of the scale per second
    static constexpr float kClipHold = 2.0f;
    static constexpr float kEps = 0.002f;
    float v = 0, peak = 0, age = 0, clip = 0;   // clip: seconds the lamp still burns
    bool primed = false;

    // peakIn: the measured peak on the same scale, below 0 when there is none (the marker then follows the bar). move false: at once.
    // dt: the seconds since the last step
    void step(float target, float peakIn, bool clipped, float dt, bool move) {
        target = clamp01(target);
        const float top = std::max(target, peakIn < 0.f ? 0.f : clamp01(peakIn));
        dt = dt > 0.f ? dt : 0.f;
        clip = clipped ? kClipHold : std::max(0.f, clip - dt);   // by the clock, also over the time the bar was not drawn
        dt = std::min(dt, 0.25f);
        if (!primed || !move) { v = target; peak = top; age = 0; primed = true; }
        else {
            const float n = v + (target - v) * (1.f - std::exp(-dt / (target > v ? kAttack : kRelease)));
            v = std::fabs(target - n) <= kEps ? target : n;
            if (top >= peak) { peak = top; age = 0; }
            else { age += dt; if (age > kHold) peak = std::max(std::max(top, v), peak - kFall * dt); }
        }
    }
};

// a width in pixels as segments of `pitch` with `gap` between them; whole pixels, so every segment is as sharp and as wide as the next
struct Cells { int n = 1; float pitch = 4, gap = 1; float width() const { return (float)n * pitch - gap; } };
inline Cells cells(float width, float scale) {
    Cells c;
    c.gap = std::max(1.f, std::floor(scale));
    c.pitch = std::max(3.f, std::floor(4.f * scale));
    c.n = std::max(1, (int)std::floor((width + c.gap) / c.pitch));
    return c;
}
inline float lit(int i, int n, float frac) { return std::min(1.f, std::max(0.f, clamp01(frac) * (float)n - (float)i)); }   // how far segment i is lit
inline int at(int n, float frac) { return std::min(n - 1, (int)std::floor(clamp01(frac) * (float)n)); }                     // the segment a position falls in

// 0 normal, 1 warn, 2 error: by the segment's middle; a zone that starts below full scale owns at least the last segment
inline int zone(int i, int n, float warnAt, float errorAt) {
    const float m = ((float)i + 0.5f) / (float)n;
    if (errorAt < 1.f && (m >= errorAt || i == n - 1)) return 2;
    if (warnAt < 1.f && (m >= warnAt || i == n - 1)) return 1;
    return 0;
}

}   // namespace level
