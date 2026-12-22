// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde landing predictor 5.5: probability areas of the ensemble's landing points, and the lost-signal position.
//
// landingAreas turns the ensemble members (lat, lon) into highest-density regions: a Gaussian kernel density estimate in local east /
// north metres around the members' mean, the threshold of probability level p being the (1 - p) quantile of the density at the members,
// and the outline of the region above it drawn by marching squares. The rings are closed (last point = first point). Longitudes are
// continuous around the members, so near the antimeridian a ring can reach 180.02 instead of jumping to -179.98.
//
// estimateNow places a sonde whose signal was lost: linear in time along the predicted path.
#pragma once
#include "dect2/sonde/sonde_predict.h"
#include <utility>
#include <vector>

namespace dect2 {
namespace sondepred {

// LandArea (level and rings) is defined in sonde_predict.h.

// One area per level, in the order of `levels` (levels outside 0..1 are skipped). Fewer than 10 members, or all within 1 m of their
// mean: empty. grid is the number of cells per side of the density grid (limited to 16..256).
std::vector<LandArea> landingAreas(const std::vector<std::pair<double, double>>& members, const std::vector<double>& levels = {0.5, 0.8, 0.95},
                                   int grid = 64);
// Even-odd test over all rings of the area.
bool insideArea(const LandArea& a, double lat, double lon);

struct NowEstimate {
    bool ok = false;                // false: the path is empty
    double lat = 0, lon = 0, altM = 0;
    double secondsToLanding = 0;    // last.unixT - unixNow (negative once landed)
    bool landed = false;            // unixNow is at or after the last point
};
// Before the first point: the first; after the last: the last (landed). The path is in time order.
NowEstimate estimateNow(const std::vector<PathPoint>& path, double unixNow);

}  // namespace sondepred
}  // namespace dect2
