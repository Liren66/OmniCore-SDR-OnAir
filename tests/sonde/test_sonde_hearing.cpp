// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde hearing help (dect2/sonde/sonde_hearing.h) on a synthetic 0.1 x 0.1 degree tile: flat ground, a descent 10 km away is
// heard low, a ridge across the line hides it, the best spot finds the far side of the ridge, cancel and missing terrain give ok false.
//
// Thresholds from the physics (403 MHz, budget 135 dB: +18 dBm out, about -119 dBm needed). Free-space loss over 10 km is
// 32.45 + 52.1 + 20 = 104.6 dB, so up to ~30 dB of diffraction is allowed. Flat ground, 2 m receiver: the radio horizon of a 2 m
// antenna is ~5.8 km, so a point on the ground 10 km away is just past the horizon and loses a few to ~15 dB: it fits, and a point
// 150 m up is in clear line of sight (~0 dB), so the < 150 m bound holds with 30 dB to spare.
// Knife edge half way (5 km): nu = H * sqrt(2 (d1 + d2) / (lambda d1 d2)) = 0.0328 * H, J(nu) = 6.9 + 20 log(sqrt((nu-0.1)^2+1) + nu-0.1),
// with H the ridge top above the line from the receiver to the point, H = ridge - h/2 (h the point's height; ridge 2 m rx). A 400 m
// ridge would be heard from h ~ 345 m, only 45 m over the bound: 1 dB of slack moves it under 300, too thin. The test ridge is
// 600 m high: J must be <= ~30 dB, nu <= ~7.5, H <= ~230 m, so h >= ~740 m; with the budget 2 dB stricter or kinder that is
// 835 m or 620 m, always over 300 m and over twice the flat result.
#include "dect2/prop/prop.h"
#include "dect2/sonde/sonde_hearing.h"
#include <cmath>
#include <cstdio>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::sondepred;

namespace {
const double kFreq = 403.0, kRxLat = 0.05, kRxLon = 0.003, kLandLat = 0.05, kLandLon = 0.0929;   // 10 km apart on the equator

prop::Terrain makeTile(int ridgeM) {
    prop::ElevTile e;
    e.name = "synthetic";
    e.latTop = 0.1; e.lonLeft = 0;
    e.dLat = e.dLon = 1.0 / 3600;   // 1 arc-second
    e.w = e.h = 361;
    e.z.assign(static_cast<size_t>(e.w) * e.h, 100);
    if (ridgeM > 0) {   // a north-south ridge ridgeM high and ~300 m wide, 5 km east of the receiver (lon 0.003 + 5 km = 0.0479)
        const int c0 = static_cast<int>(std::lround((0.0479 - 0.0) / e.dLon));
        for (int y = 0; y < e.h; y++)
            for (int x = c0 - 2; x <= c0 + 2; x++) e.z[static_cast<size_t>(y) * e.w + x] = static_cast<int16_t>(100 + ridgeM);
    }
    prop::Terrain t;
    t.tiles.push_back(e);
    return t;
}
// a vertical fall at the landing point, one point per 5 m
std::vector<PathPoint> fall() {
    std::vector<PathPoint> p;
    for (double a = 3100; a >= 100; a -= 5) p.push_back({kLandLat, kLandLon, a, 0});
    return p;
}
}

int main() {
    const prop::Terrain flat = makeTile(0), ridge = makeTile(600);
    const auto path = fall();

    HearResult a = lowestHeard(flat, kRxLat, kRxLon, 2, path, kFreq);
    CHECK(a.ok && a.lowestAglM < 150, "flat: ok %d lowest %.0f", a.ok, a.lowestAglM);

    // negative check: free-space loss alone at 10 km is about 104.6 dB, so a 100 dB budget hears nothing below 3 km
    HearResult none = lowestHeard(flat, kRxLat, kRxLon, 2, path, kFreq, 100);
    CHECK(none.ok && none.lowestAglM >= 3000 && !none.toGround, "100 dB budget: nothing heard (lowest %.0f)", none.lowestAglM);

    HearResult b = lowestHeard(ridge, kRxLat, kRxLon, 2, path, kFreq);
    CHECK(b.ok && b.lowestAglM > 300 && b.lowestAglM > 2 * a.lowestAglM, "ridge: ok %d lowest %.0f (flat %.0f)", b.ok, b.lowestAglM, a.lowestAglM);

    SpotResult s = bestSpot(ridge, path, kRxLat, kRxLon, kFreq, 5, 300);
    CHECK(s.ok && s.lowestAglM < b.lowestAglM, "spot: ok %d lowest %.0f, ridge-blocked %.0f", s.ok, s.lowestAglM, b.lowestAglM);
    const double dLand = prop::greatCircleKm(s.lat, s.lon, kLandLat, kLandLon);
    CHECK(s.ok && dLand <= 5.01, "spot %.2f km from the landing, inside the 5 km radius", dLand);
    CHECK(s.ok && std::fabs(s.distFromRxKm - prop::greatCircleKm(kRxLat, kRxLon, s.lat, s.lon)) < 1e-6, "distance from the receiver");

    int calls = 0;
    SpotResult c = bestSpot(ridge, path, kRxLat, kRxLon, kFreq, 5, 300, [&] { calls++; return true; });
    CHECK(!c.ok && calls == 1, "cancel: ok %d, asked %d times", c.ok, calls);

    HearResult d = lowestHeard(ridge, 10.0, 10.0, 2, path, kFreq);
    CHECK(!d.ok, "receiver outside the tile: ok false");
    std::vector<PathPoint> away = {{20.0, 20.0, 100, 0}};
    CHECK(!lowestHeard(ridge, kRxLat, kRxLon, 2, away, kFreq).ok, "path outside the tile: ok false");
    CHECK(!bestSpot(ridge, away, kRxLat, kRxLon, kFreq, 5, 300).ok, "spot: path outside the tile");
    CHECK(!lowestHeard(prop::Terrain{}, kRxLat, kRxLon, 2, path, kFreq).ok, "no terrain: ok false");
    CHECK(!lowestHeard(ridge, kRxLat, kRxLon, 2, std::vector<PathPoint>{}, kFreq).ok, "empty path: ok false");
    return testSummary("sonde hearing");
}
