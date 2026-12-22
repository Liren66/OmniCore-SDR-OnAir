// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde hearing help (landing predictor 5.5): from the elevation data the user already has, how low a predicted descent stays
// in line of sight of a receiver, and where near the landing a receiver would hear it lowest. Straight-line sight test over the
// terrain: free-space loss plus the delta-Bullington diffraction loss (4/3 earth) must stay within a link budget. No network, no UI.
#pragma once
#include <functional>
#include <vector>
#include "dect2/prop/prop_terrain.h"
#include "dect2/sonde/sonde_predict.h"

namespace dect2::sondepred {

struct HearResult {
    bool ok = false;          // false: the receiver or the path has no terrain
    double lowestAglM = 0;    // height above ground of the lowest path point heard; 3000 when none below 3 km is heard
    bool toGround = false;    // heard down to under 10 m above ground
};
// Receiver at ground + rxAglM; path points below 3 km above their ground are tried from the lowest up; a point is heard when its
// total path loss is within maxLossDb.
HearResult lowestHeard(const prop::Terrain& t, double rxLat, double rxLon, double rxAglM, const std::vector<PathPoint>& path,
                       double freqMHz, double maxLossDb = 135);

struct SpotResult {
    bool ok = false;          // false: cancelled, no terrain, or no spot hears the descent below 3 km
    double lat = 0, lon = 0, lowestAglM = 0, distFromRxKm = 0;
};
// The best place for a receiver 2 m above ground, on a square grid of stepM within radiusKm of the path's last point: the lowest
// lowestAglM, ties within 10 m going to the spot nearer (rxLat, rxLon). cancel() returning true stops early with ok = false. maxLossDb as above.
SpotResult bestSpot(const prop::Terrain& t, const std::vector<PathPoint>& path, double rxLat, double rxLon, double freqMHz,
                    double radiusKm = 10, double stepM = 300, const std::function<bool()>& cancel = {}, double maxLossDb = 135);

} // namespace dect2::sondepred
