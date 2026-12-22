// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window: the draggable bar between the top row (satellite list, map, next pass) and the pass list. The height is kept as a share of
// the space so it follows the window when that is resized.
#pragma once
#include <algorithm>
#include <cmath>

namespace passsplit {

constexpr float kDefaultMap = 0.56f, kDefaultNoMap = 0.40f;   // the share of the space for the top row until the user drags the bar

// The height of the top row. frac <= 0 means "not dragged yet": the default share. The row keeps at least minTop, and the pass list and the
// timeline below keep at least minBelow.
inline float topHeight(float frac, bool showMap, float avail, float minTop, float minBelow) {
    const float f = frac > 0 ? frac : (showMap ? kDefaultMap : kDefaultNoMap);
    float h = avail * f;
    const float hi = std::max(minTop, avail - minBelow);
    return std::floor(std::min(std::max(h, minTop), hi));
}

// The share for a dragged height, clamped so a later, smaller window still keeps both parts visible.
inline float fracFor(float topH, float avail) {
    if (avail <= 1) return 0;
    return std::min(0.85f, std::max(0.15f, topH / avail));
}

// Where the map goes in the top row. Wide enough: beside the next-pass panel. Narrower (a small window, a phone): above it, so the map never
// vanishes while a window is dragged smaller (#984). `u` is the UI scale (gUi).
struct TopRow { bool sideBySide; float mapW, mapH, detailH; };
inline TopRow topRow(float W, float topH, float u, float gap) {
    TopRow r{};
    r.sideBySide = W >= 760 * u;
    if (r.sideBySide) { r.mapW = W; r.mapH = topH; r.detailH = topH; return r; }
    r.mapW = W;
    r.mapH = std::floor(std::max(80.f * u, topH * 0.55f));
    r.detailH = std::max(60.f * u, topH - r.mapH - gap);
    return r;
}

}  // namespace passsplit
