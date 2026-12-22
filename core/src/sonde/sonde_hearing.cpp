// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde hearing help: see core/include/dect2/sonde/sonde_hearing.h.
#include "dect2/sonde/sonde_hearing.h"
#include "dect2/prop/prop.h"
#include <algorithm>
#include <cmath>

namespace dect2::sondepred {
namespace {
const double kPi = 3.14159265358979323846, kAeM = 8.5e6;   // 4/3 earth radius, m
const double kMaxAglM = 3000;

struct Cand { double lat, lon, alt, agl; };

// path points under 3 km above their ground (ground known), lowest first
std::vector<Cand> lowCands(const prop::Terrain& t, const std::vector<PathPoint>& path) {
    std::vector<Cand> c;
    for (const auto& p : path) {
        double g = 0;
        if (!std::isfinite(p.lat) || !std::isfinite(p.lon) || !std::isfinite(p.altM) || !t.heightAt(p.lat, p.lon, g)) continue;
        const double agl = std::max(p.altM - g, 0.0);
        if (agl < kMaxAglM) c.push_back({p.lat, p.lon, p.altM, agl});
    }
    std::stable_sort(c.begin(), c.end(), [](const Cand& a, const Cand& b) { return a.agl < b.agl; });
    return c;
}

// heard when free-space loss over the slant range plus the terrain diffraction loss (delta-Bullington, 4/3 earth) stays within maxLossDb;
// terrainLoss takes antenna heights above their local ground: the receiver is the profile start, the path point its end
bool heardAt(const prop::Terrain& t, double rxLat, double rxLon, double rxAglM, double hrAsl, const Cand& c, double fMHz, double maxLossDb) {
    const double dM = prop::greatCircleKm(rxLat, rxLon, c.lat, c.lon) * 1000;
    if (dM < 30) return true;   // overhead
    const double slantKm = std::max(std::hypot(dM, c.alt - hrAsl) / 1000, 0.03);
    const double fspl = 32.45 + 20 * std::log10(fMHz) + 20 * std::log10(slantKm);
    if (fspl > maxLossDb) return false;
    const int n = std::min(400, std::max(3, static_cast<int>(dM / 30) + 1));
    const prop::Profile pr = prop::pathProfile(t, rxLat, rxLon, c.lat, c.lon, n);
    if (!pr.complete || pr.hM.size() < 3) return false;
    const prop::TerrainLoss tl = prop::terrainLoss(pr, rxAglM, c.agl, fMHz);
    return fspl + tl.diffractionDb <= maxLossDb;
}

// lowest clear candidate with agl <= bound; false when there is none
bool scan(const prop::Terrain& t, double rxLat, double rxLon, double rxAglM, const std::vector<Cand>& cands, double fMHz,
          double maxLossDb, double bound, double& aglOut) {
    double g = 0;
    if (!t.heightAt(rxLat, rxLon, g)) return false;
    const double hr = g + rxAglM;
    for (const auto& c : cands) {
        if (c.agl > bound) break;
        if (heardAt(t, rxLat, rxLon, rxAglM, hr, c, fMHz, maxLossDb)) { aglOut = c.agl; return true; }
    }
    return false;
}
} // namespace

HearResult lowestHeard(const prop::Terrain& t, double rxLat, double rxLon, double rxAglM, const std::vector<PathPoint>& path,
                       double freqMHz, double maxLossDb) {
    HearResult r;
    double g = 0;
    if (t.empty() || freqMHz <= 0 || !t.heightAt(rxLat, rxLon, g)) return r;
    const std::vector<Cand> cands = lowCands(t, path);
    if (path.empty() || (cands.empty() && std::none_of(path.begin(), path.end(), [&](const PathPoint& p) { double h; return t.heightAt(p.lat, p.lon, h); }))) return r;
    r.ok = true;
    double agl = kMaxAglM;
    if (!scan(t, rxLat, rxLon, rxAglM, cands, freqMHz, maxLossDb, kMaxAglM, agl)) agl = kMaxAglM;
    r.lowestAglM = agl;
    r.toGround = agl < 10;
    return r;
}

SpotResult bestSpot(const prop::Terrain& t, const std::vector<PathPoint>& path, double rxLat, double rxLon, double freqMHz,
                    double radiusKm, double stepM, const std::function<bool()>& cancel, double maxLossDb) {
    SpotResult out;
    if (t.empty() || path.empty() || freqMHz <= 0 || radiusKm <= 0 || stepM < 1) return out;
    const std::vector<Cand> cands = lowCands(t, path);
    if (cands.empty()) return out;
        const double cLat = path.back().lat, cLon = path.back().lon;
    const double mPerDegLat = 111320.0;
    const double cosLat = std::max(std::cos(cLat * kPi / 180), 0.01);   // near a pole the grid gets as wide as it can
    struct Spot { double lat, lon, agl, dKm; };
    std::vector<Spot> found;
    double best = kMaxAglM;
    const int nSteps = static_cast<int>(radiusKm * 1000 / stepM);
    for (int iy = -nSteps; iy <= nSteps; iy++) {
        for (int ix = -nSteps; ix <= nSteps; ix++) {
            if (cancel && cancel()) return out;
            const double n = iy * stepM, e = ix * stepM;
            if (std::hypot(n, e) > radiusKm * 1000) continue;
            const double lat = cLat + n / mPerDegLat;
            if (lat > 90 || lat < -90) continue;
            double lon = cLon + e / (mPerDegLat * cosLat);
            if (lon >= 180) lon -= 360;
            if (lon < -180) lon += 360;
            double agl = 0;
            // a spot only counts when it beats the best so far by up to 10 m (ties are decided below)
            if (!scan(t, lat, lon, 2.0, cands, freqMHz, maxLossDb, std::min(best + 10, kMaxAglM), agl)) continue;
            found.push_back({lat, lon, agl, prop::greatCircleKm(rxLat, rxLon, lat, lon)});
            best = std::min(best, agl);
        }
    }
    if (found.empty()) return out;
    const Spot* pick = nullptr;
    for (const auto& s : found) {
        if (s.agl > best + 10) continue;
        if (!pick || s.dKm < pick->dKm) pick = &s;
    }
    out.ok = true;
    out.lat = pick->lat; out.lon = pick->lon; out.lowestAglM = pick->agl; out.distFromRxKm = pick->dKm;
    return out;
}

} // namespace dect2::sondepred
