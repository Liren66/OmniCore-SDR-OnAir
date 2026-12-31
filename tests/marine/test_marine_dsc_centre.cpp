// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where to centre the capture so that the most chosen DSC channels fit (dscBestCentre, marine_bands.h).
#include "dect2/marine/marine_bands.h"
#include <cstdio>
#include <vector>

using namespace dect2::marine;

static int failures = 0;
static void check(const char* what, const std::vector<double>& ch, double rate, size_t fit, double lo, double hi) {
    const double c = dscBestCentre(ch, rate);
    const size_t n = dscInCapture(ch, c, rate).size();
    if (n != fit || c < lo || c > hi) { failures++; std::printf("FAIL %s: centre %.0f holds %zu, expected %zu in %.0f..%.0f\n", what, c, n, fit, lo, hi); }
}

int main() {
    check("nothing chosen", {}, 250e3, 0, 0, 0);
    check("a rate without a usable span", {2187.5e3}, 10e3, 0, 0, 0);
    check("one channel", {2187.5e3}, 250e3, 1, 2187.5e3, 2187.5e3);
    // one alone far below, three together: the three win whatever the order of the list
    check("the larger group", {8415e3, 2187.5e3, 8414.5e3, 8416e3}, 250e3, 3, 8415.25e3, 8415.25e3);
    // 250 kHz takes 234 kHz: 6312 to 6331.5 kHz all fit, 4 MHz does not
    check("two sides of a band", {4207.5e3, 6312e3, 6312.5e3, 6331e3, 6331.5e3}, 250e3, 4, 6321.75e3, 6321.75e3);
    check("a wide capture", {4207.5e3, 6312e3, 8414.5e3}, 10e6, 3, 6311e3, 6311e3);
    // of two pairs the closer one
    check("equal counts", {2000e3, 2100e3, 4207.5e3, 4208e3}, 250e3, 2, 4207.75e3, 4207.75e3);
    // exactly the usable width apart is one channel too wide for a dial that was rounded; a little less fits
    check("at the edge", {8000e3, 8233e3}, 250e3, 2, 8116.5e3, 8116.5e3);
    check("past the edge", {8000e3, 8235e3}, 250e3, 1, 8000e3, 8000e3);
    std::printf(failures ? "%d failure(s)\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
