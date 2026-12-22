// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The height of the spectrum above the mode's tabs (main_tabs_unified.inc), without ImGui so tests/app/test_uni_split.cpp can check it.
// Until the divider is dragged the spectrum takes its automatic size (at least 440 px or 68 % of the height, as before); once dragged
// the divider goes where it is put, between a 120 px spectrum and 150 px of tabs (before 5.5 the automatic floor held it at 68 - 70 %,
// so on a small window the divider under the spectrum could not be moved and the map below it could not grow).
#pragma once
#include <algorithm>
#include <cmath>

namespace unisplit {

inline float specHeight(float restY, float gap, float top, bool userSet, float ui) {
    const float lo = 120 * ui, hi = std::max(lo, restY - gap - 150 * ui);
    const float want = userSet ? restY * top : std::max(restY * top, std::min(440 * ui, restY * 0.68f));
    return std::round(std::clamp(want, lo, hi));   // rounded: a share read back gives the same pixel
}

// the share after a drag of dy pixels from a spectrum of curH: starts from what is on screen, so the first drag does not jump
inline float dragTop(float curH, float dy, float restY) {
    const float r = std::max(1.f, restY);
    return std::clamp((curH + dy) / r, 0.05f, 0.95f);
}

}  // namespace unisplit
