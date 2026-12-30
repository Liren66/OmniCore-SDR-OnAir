// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where in a capture are signals, how wide are they (the first stage of the signal identifier, sig_ident.h). Two transforms of the capture:
// a fine spectrum (about 30 Hz per bin) and a grid of short ones that keeps the time. From them, in this order:
//   1. what stands strongDb above the floor, drawn at the resolution of a channel (about 500 Hz to 2 kHz);
//   2. what is left of the grid, averaged over 1, 2, 4 ... spectra and 1, 4, 16 ... bins: bursts and hops, which the mean over the capture hides;
//   3. what is left of the fine spectrum, averaged over 1, 2, 4 ... bins: a narrow line is seen in a narrow average, a weak wide signal in a wide one.
// The limits of 2 and 3 are not a level: they follow from the noise floor and the number of averaged values, so that noise alone passes about once in a hundred captures.
// Pieces of one signal are joined at the end (joinPieces in sig_find.cpp has the rules).
#pragma once
#include "dect2/engine/sig_ident.h"
#include <vector>

namespace dect2 {
namespace sigid {

std::vector<Region> detectRegions(const cf32* x, size_t n, double fs, double strongDb);

} // namespace sigid
} // namespace dect2
