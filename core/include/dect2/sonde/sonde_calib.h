// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Self-calibration of the landing spread (5.5). While a sonde falls, the first prediction with a spread at each height band (10, 5, 2, 1,
// 0.5 and 0.2 km above ground) is kept. When the sonde has landed, the distance from each kept prediction to the real landing point is
// scored against that prediction's 50 % and 95 % radii. Over the last 100 flights the ratio error / r50 says whether the ellipses this
// station draws are too small (factor above 1) or too large (below 1); spreadFactor() is that correction per band.
#pragma once
#include "dect2/sonde/sonde_predict.h"
#include <deque>
#include <string>
#include <vector>

namespace dect2 {

class SondeCalib {
public:
    static constexpr double kBands[6] = {10000, 5000, 2000, 1000, 500, 200};
    // The band whose height is at or above aglM and within 400 m of it; -1 when there is none.
    static int bandFor(double aglM);
    // p.r50M and p.r95M must be the radii BEFORE the spread factor (divide the displayed radii by the factor used for that prediction),
    // otherwise spreadFactor() replaces the factor instead of correcting it.
    // Keeps the first prediction with a spread per band per serial (40 serials at most, the oldest dropped).
    void note(const std::string& serial, double aglM, const SondePrediction& p);
    // Scores the flight when aglM < 150 and vzMs > -2, or when the sonde has been still for 60 s; once per serial. True when scored now.
    bool landed(const std::string& serial, double lat, double lon, double aglM, double vzMs, double stillS);
    // 1.0 until the band has 5 flights; then clamp(median(error / r50), 0.5, 3). Heights between bands take the nearest band.
    double spreadFactor(double aglM) const;
    struct BandStat { int n = 0; double medianErrM = 0, in50 = 0, in95 = 0; };
    BandStat stat(int band) const;
    std::string save() const;
    bool load(const std::string& text);   // replaces the flights; lines it does not know are ignored; true when at least one flight came in
private:
    struct Pred { bool has = false; double lat = 0, lon = 0, r50 = 0, r95 = 0; };
    struct Pending { std::string serial; Pred p[6]; bool scored = false; };
    struct Flight { bool has[6] = {}; double err[6] = {}, r50[6] = {}; bool in50[6] = {}, in95[6] = {}; };
    std::deque<Pending> pending_;   // oldest first
    std::deque<Flight> flights_;    // oldest first, at most 100
};

}  // namespace dect2
