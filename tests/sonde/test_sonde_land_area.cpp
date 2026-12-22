// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Landing predictor 5.5: the probability areas of an ensemble (rings of the highest-density regions) and the lost-signal position.
// Fixed seeds; no network.
#include "dect2/sonde/sonde_land_area.h"
#include <cmath>
#include <cstdio>
#include <random>
#include "../common/test_util.h"
using namespace dect2::sondepred;

namespace {
const double kD = 3.14159265358979323846 / 180, kR = 6371000.0;
double distM(double la, double lo, double la2, double lo2) {
    double dl = std::fmod(lo - lo2, 360.0);
    if (dl > 180) dl -= 360;
    if (dl < -180) dl += 360;
    return std::hypot(dl * kD * kR * std::cos(la2 * kD), (la - la2) * kD * kR);
}
// n points, Gaussian with sigma metres around (lat, lon) shifted by (e0, n0) metres
void gauss(std::vector<std::pair<double, double>>& v, std::mt19937& rng, int n, double lat, double lon, double sigma, double e0 = 0, double n0 = 0) {
    std::normal_distribution<double> g(0.0, sigma);
    for (int i = 0; i < n; i++) {
        const double e = e0 + g(rng), nn = n0 + g(rng);
        v.emplace_back(lat + nn / kR / kD, lon + e / (kR * std::cos(lat * kD)) / kD);
    }
}
double meanRadius(const LandArea& a, double lat, double lon) {
    double s = 0; int n = 0;
    for (const auto& r : a.rings) for (const auto& p : r) { s += distM(p.first, p.second, lat, lon); n++; }
    return n ? s / n : 0;
}
}  // namespace

int main() {
    const double lat0 = 25.2, lon0 = 55.3;
    // ---- one Gaussian blob: ring radii and the share of a fresh sample inside
    {
        std::mt19937 rng(12345);
        std::vector<std::pair<double, double>> m, fresh;
        gauss(m, rng, 2000, lat0, lon0, 500);
        gauss(fresh, rng, 2000, lat0, lon0, 500);
        const auto areas = landingAreas(m);
        CHECK(areas.size() == 3 && areas[0].level == 0.5 && areas[1].level == 0.8 && areas[2].level == 0.95, "three areas in the order asked: %zu", areas.size());
        if (areas.size() == 3) {
            const double r50 = meanRadius(areas[0], lat0, lon0), r95 = meanRadius(areas[2], lat0, lon0);
            printf("blob: 50%% ring %.0f m, 95%% ring %.0f m\n", r50, r95);
            CHECK(areas[0].rings.size() == 1 && areas[2].rings.size() >= 1, "one 50 %% ring, at least one 95 %% ring (a small island in the thin tail is allowed): %zu, %zu", areas[0].rings.size(), areas[2].rings.size());
            CHECK(std::fabs(r50 - 589) < 589 * 0.15, "50%% ring radius %.0f m (589 m +-15%%)", r50);
            CHECK(std::fabs(r95 - 1224) < 1224 * 0.15, "95%% ring radius %.0f m (1224 m +-15%%)", r95);
            for (const auto& a : areas)
                for (const auto& r : a.rings)
                    CHECK(r.size() >= 4 && r.front() == r.back(), "rings are closed");
            int in50 = 0, in95 = 0;
            for (const auto& p : fresh) { in50 += insideArea(areas[0], p.first, p.second); in95 += insideArea(areas[2], p.first, p.second); }
            const double s50 = in50 / 2000.0, s95 = in95 / 2000.0;
            printf("blob: fresh share inside 50%% %.3f, 95%% %.3f\n", s50, s95);
            CHECK(s50 > 0.45 && s50 < 0.55, "share inside the 50%% area %.3f", s50);
            CHECK(s95 > 0.92 && s95 < 0.98, "share inside the 95%% area %.3f", s95);
            CHECK(insideArea(areas[0], lat0, lon0), "the centre is inside");
            CHECK(!insideArea(areas[0], lat0 + 0.1, lon0), "11 km away is outside");
        }
    }
    // ---- two lobes 5 km apart: two rings in the 50 % area
    {
        std::mt19937 rng(777);
        std::vector<std::pair<double, double>> m;
        gauss(m, rng, 500, lat0, lon0, 300, -2500, 0);
        gauss(m, rng, 500, lat0, lon0, 300, 2500, 0);
        const auto areas = landingAreas(m);
        CHECK(areas.size() == 3 && areas[0].rings.size() == 2, "two lobes, two rings: %zu", areas.empty() ? 0 : areas[0].rings.size());
        if (areas.size() == 3 && areas[0].rings.size() == 2) {
            CHECK(insideArea(areas[0], lat0, lon0 - 2500 / (kR * std::cos(lat0 * kD)) / kD), "the west lobe is inside");
            CHECK(insideArea(areas[0], lat0, lon0 + 2500 / (kR * std::cos(lat0 * kD)) / kD), "the east lobe is inside");
            CHECK(!insideArea(areas[0], lat0, lon0), "the gap between the lobes is outside");
        }
    }
    // ---- too few, or all at one point: no areas
    {
        std::mt19937 rng(5);
        std::vector<std::pair<double, double>> few;
        gauss(few, rng, 5, lat0, lon0, 500);
        CHECK(landingAreas(few).empty(), "5 members: empty");
        std::vector<std::pair<double, double>> same(200, {lat0, lon0});
        CHECK(landingAreas(same).empty(), "200 identical members: empty");
        CHECK(landingAreas({}).empty(), "no members: empty");
        for (int n = 0; n <= 9; n++) {
            std::vector<std::pair<double, double>> v;
            gauss(v, rng, n, lat0, lon0, 500);
            CHECK(landingAreas(v).empty(), "%d members: empty", n);
        }
        // 10 members all within a metre
        std::vector<std::pair<double, double>> tight;
        for (int i = 0; i < 20; i++) tight.emplace_back(lat0 + (i % 3) * 1e-8, lon0 + (i % 2) * 1e-8);
        CHECK(landingAreas(tight).empty(), "members within 1 m: empty");
    }
    // ---- antimeridian: no 360 degree jump
    {
        std::mt19937 rng(99);
        std::vector<std::pair<double, double>> m;
        gauss(m, rng, 400, 10.0, 179.99, 300);
        const auto areas = landingAreas(m);
        CHECK(areas.size() == 3 && !areas[0].rings.empty(), "areas at lon 179.99");
        for (const auto& a : areas)
            for (const auto& r : a.rings)
                for (const auto& p : r) CHECK(std::fabs(p.second - 179.99) < 0.1, "ring lon %.4f within 0.1 degree of 179.99", p.second);
        // members on both sides of the line
        std::mt19937 rng2(100);
        std::vector<std::pair<double, double>> across;
        gauss(across, rng2, 400, 10.0, 179.999, 800);
        for (auto& p : across) if (p.second > 180) p.second -= 360;
        const auto ac = landingAreas(across);
        CHECK(ac.size() == 3 && !ac[2].rings.empty(), "areas across the antimeridian");
        for (const auto& a : ac)
            for (const auto& r : a.rings)
                for (const auto& p : r) { const double d = std::fmod(std::fabs(p.second - 179.999), 360.0); CHECK(d < 0.1 || d > 359.9, "ring lon %.4f near the line", p.second); }
        CHECK(!ac.empty() && insideArea(ac[0], 10.0, 179.999), "inside test across the line");
    }
    // ---- estimateNow
    {
        const std::vector<PathPoint> path = {{10, 20, 30000, 1000}, {11, 21, 15000, 1100}, {12, 23, 0, 1200}};
        const NowEstimate mid = estimateNow(path, 1100);
        CHECK(mid.ok && !mid.landed && distM(mid.lat, mid.lon, 11, 21) < 1 && std::fabs(mid.altM - 15000) < 1 && std::fabs(mid.secondsToLanding - 100) < 1e-9, "middle point");
        const NowEstimate q = estimateNow(path, 1050);
        CHECK(q.ok && std::fabs(q.lat - 10.5) < 1e-9 && std::fabs(q.lon - 20.5) < 1e-9 && std::fabs(q.altM - 22500) < 1e-6, "halfway on the first leg");
        const NowEstimate before = estimateNow(path, 500);
        CHECK(before.ok && !before.landed && before.lat == 10 && before.lon == 20 && before.secondsToLanding == 700, "before the first point: the first");
        const NowEstimate after = estimateNow(path, 1300);
        CHECK(after.ok && after.landed && after.lat == 12 && after.lon == 23 && after.altM == 0 && after.secondsToLanding < 0, "after the end: landed, %.0f s", after.secondsToLanding);
        CHECK(!estimateNow({}, 0).ok, "empty path: not ok");
        // across the antimeridian the position goes the short way
        const std::vector<PathPoint> w = {{0, 179.9, 100, 0}, {0, -179.9, 0, 100}};
        const NowEstimate wc = estimateNow(w, 50);
        CHECK(wc.ok && std::fabs(std::fabs(wc.lon) - 180) < 0.01, "short way across the antimeridian: lon %.3f", wc.lon);
    }
    return testSummary("sonde_land_area");
}
