// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Does this signal look like that mode? The rules of sig_ident.cpp ask for a few traits per mode; here all measured features (featureVector: widths,
// envelope, clocks, tones, bursts, the shape of the band, ...) are compared at once with what the same features measured on the mode's own test
// signals at four signal levels, on a clean channel and in the field (sig_likeness_gen.cpp, written by tools/fit_likeness.py). A feature that is expected and absent, or there and not
// expected, counts against the mode; a single odd value costs a limited amount.
#pragma once
#include <string>
#include <vector>

namespace dect2 {
namespace sigid {

constexpr int kLikeFeatures = 57;   // the numbers of featureVector() before the modulation class, which is the last one
struct Likeness {
    const char* modeId; const char* subId;
    float usual;                     // the likelihood its own signals get (median)
    float present[kLikeFeatures];    // how often the feature is found, percent
    float mid[kLikeFeatures], spread[kLikeFeatures];
    float mods[16];                  // how often each modulation class is reported, percent
};
extern const Likeness kLikeness[];   // up to 25 rows a mode (five kinds of station, each at up to five levels), next to each other
extern const int kLikenessCount;
extern const float kLikeRange[kLikeFeatures];
// what each feature counts: its being there or not, and its value; learned from the test signals, so that the likelihood is that of a right answer
extern const float kLikeFound[kLikeFeatures], kLikeWeight[kLikeFeatures], kLikeMods;

struct LikeScore { const char* modeId; const char* subId; double like; };   // like: 0 .. 1, 1 the best fit
// good: 0 .. 1, how well the best one fits compared with the mode's own signals (0: like nothing that was ever measured, the likeness says nothing)
std::vector<LikeScore> likeness(const std::vector<float>& features, double& good);

} // namespace sigid
} // namespace dect2
