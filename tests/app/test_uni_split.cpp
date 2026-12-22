// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The divider between the spectrum and the mode's tabs (the map of Radiosonde sits in them): a user on a 900 px window could not move it,
// the automatic floor of 68 % held it between 68 and 70 %. Dragged, it goes where it is put; untouched, the old automatic size stays.
#include "../../app/ui/uni_split.h"
#include <cstdio>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { std::printf("FAIL: %s\n", what); fails++; } }

int main() {
    const float rest = 600, gap = 5, ui = 1;
    // untouched: the automatic size of before (at least 440 px or 68 %)
    check(unisplit::specHeight(rest, gap, 0.58f, false, ui) == 408, "untouched: 68 % of a 600 px column, as before");
    check(unisplit::specHeight(1200, gap, 0.58f, false, ui) == 696, "untouched, tall window: 58 %");
    // dragged up: the spectrum shrinks well below 68 %, the tabs (and the map in them) grow
    float h = unisplit::specHeight(rest, gap, 0.58f, false, ui);
    float top = unisplit::dragTop(h, -250, rest);
    const float up = unisplit::specHeight(rest, gap, top, true, ui);
    std::printf("600 px column: automatic %.0f px, dragged 250 px up %.0f px (tabs %.0f px)\n", h, up, rest - gap - up);
    check(up < 0.4f * rest && up == 158, "dragged up 250 px: the spectrum is 158 px, the tabs get the rest");
    // the first drag starts from what is on screen (no jump)
    check(unisplit::specHeight(rest, gap, unisplit::dragTop(h, 0, rest), true, ui) == h, "a drag of 0 px leaves the divider where it was");
    // limits: at least 120 px of spectrum and 150 px of tabs
    check(unisplit::specHeight(rest, gap, 0.01f, true, ui) == 120, "never under 120 px of spectrum");
    check(unisplit::specHeight(rest, gap, 0.99f, true, ui) == rest - gap - 150, "never under 150 px of tabs");
    check(unisplit::specHeight(200, gap, 0.5f, true, ui) == 120, "a column too small for both: the spectrum keeps 120 px");
    // dragged down: the spectrum grows past the old 70 % limit
    check(unisplit::specHeight(rest, gap, unisplit::dragTop(h, 30, rest), true, ui) == 438, "dragged down 30 px: 438 px");
    std::printf(fails ? "uni_split: %d FAILED\n" : "uni_split: all passed\n", fails);
    return fails ? 1 : 0;
}
