// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Accuracy of the 5.5 landing predictor on simulated flights (tests/sonde/sonde_predict_sim.h), against the 4.0 configuration run by the same
// code on the same flights: one forecast at sigma 2.5, no wind bank, no burst prior, burst 30 km / 5 m/s from the settings. Five groups of
// 20 seeded flights:
//   a) three weather models (one with a 3 m/s bias, the others 1.5..3 m/s errors), ascent missed so the forecast carries the flight;
//   b) a front in the lowest kilometre, with a near-ground forecast at 0.8 m/s;
//   c) ascent missed, the wind bank holding a flight launched an hour earlier, 20..30 km away;
//   d) climbing with a burst timer (predicted every 2 km of the climb against the true landing);
//   e) climbing, the launch site history holding 5 earlier flights; burst and fall rate of history and target drawn independently from a site distribution.
// Checks per group: the 5.5 median error beats 4.0 at 5 km and 2 km above the ground (climbing: at 10 km and 20 km height), the 50 % radius
// and area hold 25..85 % of the true landings, the 95 % radius and area hold more than 75 % (pooled over the group's predictions), and the
// run takes under 120 s. Prints the table for the doc.
#include "sonde_predict_sim.h"
#include "dect2/sonde/sonde_burst_prior.h"
#include "dect2/sonde/sonde_land_area.h"
#include "dect2/sonde/sonde_wind_bank.h"
#include "dect2/sonde/sonde_wx_models.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::sondepred;

namespace {
constexpr int kFlights = 20, kMembers = 100, kSlots = 16;
const double kHeights[] = {10000, 5000, 2000, 1000, 500, 200};
const char* kHName[] = {"10 km", "5 km", "2 km", "1 km", "500 m", "200 m"};
enum { V40, V55 };

// errors by slot (descending: the six heights; climbing: slot k = 2k km of height) and the coverage of the 5.5 spread
struct Acc {
    std::vector<double> e[2][kSlots];
    int n55 = 0, engaged = 0;   // 5.5 predictions, and those where the feature under test went in (bank used, burst prior of the expected kind)
    int cn = 0, c50 = 0, c95 = 0, an = 0, a50 = 0, a95 = 0;
};

double med(std::vector<double> v) {
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

void cover(Acc& A, const SondePrediction& d, const sim::Flight& F, double e) {
    if (d.hasSpread) { A.cn++; A.c50 += e <= d.r50M; A.c95 += e <= d.r95M; }
    const LandArea *a50 = nullptr, *a95 = nullptr;
    for (const LandArea& a : d.areas) { if (std::fabs(a.level - 0.5) < 1e-6) a50 = &a; if (std::fabs(a.level - 0.95) < 1e-6) a95 = &a; }
    if (a50 && a95) { A.an++; A.a50 += insideArea(*a50, F.landLat, F.landLon); A.a95 += insideArea(*a95, F.landLat, F.landLon); }
}

SondePredictOpts baseOpts(unsigned seed) {
    SondePredictOpts o;   // burst 30 km / 5 m/s are the defaults: the settings
    o.members = kMembers; o.seed = seed;
    return o;
}

std::function<bool(double, double, double&)> demOf(const sim::Flight& F) {   // the terrain model: the truth plus a 5 m error varying over a few hundred metres
    return [&F](double la, double lo, double& h) { h = F.ground.at(la, lo) + 5 * std::sin(la * 3000) * std::cos(lo * 2000); return true; };
}

// The descent: both configurations predicted at 10 / 5 / 2 / 1 km and 500 / 200 m above the ground (as the 4.0 harness).
void descend(const sim::Flight& F, unsigned seed, const SondePredictEnv& env40, const SondePredictEnv& env55, Acc& A) {
    SondeLandTracker tr;
    int next = 0;
    for (const sim::Frame& f : F.frames) {
        tr.addFix(f.t, f.lat, f.lon, f.alt, f.tempC);
        if (!f.desc) continue;
        int slot = -1;
        while (next < 6 && f.trueAgl < kHeights[next]) { slot = next; next++; }
        if (slot < 0) continue;
        if (kHeights[slot] - f.trueAgl > 400) continue;   // first heard well below that height (missed ascent)
        const SondePrediction a = tr.predict(baseOpts(seed), env40);
        const SondePrediction b = tr.predict(baseOpts(seed), env55);
        if (a.valid) A.e[V40][slot].push_back(sim::errM(a.lat, a.lon, F.landLat, F.landLon));
        if (b.valid) {
            const double e = sim::errM(b.lat, b.lon, F.landLat, F.landLon);
            A.e[V55][slot].push_back(e);
            cover(A, b, F, e);
            A.n55++; A.engaged += b.usedBank;
        }
    }
}

// The climb: predicted every 2 km of height until the burst. timer: the sonde reports its cut-down timer, set killAfterS after launch (the
// flight ends at the timer or at the balloon's own burst, whichever comes first, as with a real backstop timer). site: the launch site's history.
void climb(const sim::Flight& F, unsigned seed, double killAfterS, const SondeSite* site, const char* expectFrom, Acc& A) {
    const bool timer = killAfterS > 0;
    double tBurst = 0;
    for (const sim::Frame& f : F.frames) if (f.desc) { tBurst = f.t; break; }
    if (tBurst <= 0) return;
    const auto fc = F.forecast(2.0, seed + 99);
    SondePredictEnv env40, env55;
    env40.ground = demOf(F); env40.forecast = &fc;
    env55.ground = demOf(F); env55.forecast = &fc;
    SondeLandTracker tr;
    int next = 1;
    for (const sim::Frame& f : F.frames) {
        if (f.desc) break;
        tr.addFix(f.t, f.lat, f.lon, f.alt, f.tempC);
        if (next >= kSlots || f.alt < 2000.0 * next) continue;
        const int slot = next++;
        const Rates r = tr.smoothedRates(30);
        const int kill = timer ? std::max(0, (int)std::lround(F.frames.front().t + killAfterS - f.t)) : -1;
        const BurstPrior bp = burstPrior(kill, f.t, f.alt, r.ok && r.vz > 0.5 ? r.vz : 0, site, 30000, 5.0);
        env55.burst = &bp;
        const SondePrediction a = tr.predict(baseOpts(seed), env40);
        const SondePrediction b = tr.predict(baseOpts(seed), env55);
        if (a.valid) A.e[V40][slot].push_back(sim::errM(a.lat, a.lon, F.landLat, F.landLon));
        if (b.valid) {
            const double e = sim::errM(b.lat, b.lon, F.landLat, F.landLon);
            A.e[V55][slot].push_back(e);
            cover(A, b, F, e);
            A.n55++; A.engaged += b.burstFrom == expectFrom;
        }
    }
}

// What a launch site would have learnt from a flight: its burst height, sea-level fall rate and climb rate.
void learn(const sim::Flight& H, SondeSite& s) {
    double burst = 0, kSum = 0, cSum = 0; int kN = 0, cN = 0;
    for (const sim::Frame& f : H.frames) {
        if (!f.desc) { burst = std::max(burst, f.alt); if (f.alt > 1000 && f.alt < 10000) { cSum += f.vz; cN++; } }
        else if (f.trueAgl > 1500 && f.trueAgl < 6000) { kSum += -f.vz * std::sqrt(H.rho(f.alt) / H.rho(0)); kN++; }
    }
    if (burst > 0) s.burstsM.push_back((float)burst);
    if (kN) s.fallK.push_back((float)(kSum / kN));
    if (cN) s.climbMs.push_back((float)(cSum / cN));
}

struct Row { const char* name; Acc A; bool climbing; };

void printRow(const Row& R) {
    printf("\n%s (%d flights): median error, metres, 4.0 -> 5.5 (samples)\n", R.name, kFlights);
    if (R.climbing) { printf("%-12s", "height"); for (int s : {2, 3, 4, 5, 7, 10, 12, 14}) printf("| %2d km        ", 2 * s); }
    else { printf("%-12s", "above ground"); for (int s = 0; s < 6; s++) printf("| %-13s", kHName[s]); }
    printf("\n%-12s", "");
    const std::vector<int> slots = R.climbing ? std::vector<int>{2, 3, 4, 5, 7, 10, 12, 14} : std::vector<int>{0, 1, 2, 3, 4, 5};
    for (int s : slots) {
        if (R.A.e[V40][s].empty() || R.A.e[V55][s].empty()) { printf("| %-13s", "-"); continue; }
        char b[40]; snprintf(b, sizeof b, "%.0f->%.0f (%zu)", med(R.A.e[V40][s]), med(R.A.e[V55][s]), R.A.e[V55][s].size());
        printf("| %-13s", b);
    }
    printf("\n5.5 truth inside r50 / r95: %.0f%% / %.0f%% (%d); inside the 50 / 95 %% area: %.0f%% / %.0f%% (%d)\n",
           R.A.cn ? 100.0 * R.A.c50 / R.A.cn : NAN, R.A.cn ? 100.0 * R.A.c95 / R.A.cn : NAN, R.A.cn,
           R.A.an ? 100.0 * R.A.a50 / R.A.an : NAN, R.A.an ? 100.0 * R.A.a95 / R.A.an : NAN, R.A.an);
}

void check(const Row& R, const std::vector<int>& slots, double engagedMin, bool calibrated = false) {
    CHECK(R.A.n55 > 0 && R.A.engaged > engagedMin * R.A.n55, "%s: the feature went in on only %d of %d predictions", R.name, R.A.engaged, R.A.n55);
    for (int s : slots) {
        const std::string h = R.climbing ? std::to_string(2 * s) + " km high" : std::string(kHName[s]) + " above ground";
        CHECK(R.A.e[V40][s].size() >= 8 && R.A.e[V55][s].size() >= 8, "%s, %s: only %zu / %zu predictions", R.name, h.c_str(), R.A.e[V40][s].size(), R.A.e[V55][s].size());
        const double a = med(R.A.e[V40][s]), b = med(R.A.e[V55][s]);
        CHECK(b < a, "%s, %s: 5.5 median %.0f m, 4.0 %.0f m", R.name, h.c_str(), b, a);
    }
    CHECK(R.A.cn >= 30 && R.A.an >= 30, "%s: only %d / %d predictions with a spread / areas", R.name, R.A.cn, R.A.an);
    if (R.A.cn >= 30) {
        const double c50 = (double)R.A.c50 / R.A.cn, c95 = (double)R.A.c95 / R.A.cn;
        CHECK(c50 > 0.25 && c50 < 0.85, "%s: %.0f %% inside r50", R.name, 100 * c50);
        CHECK(c95 > 0.75, "%s: %.0f %% inside r95", R.name, 100 * c95);
        if (calibrated) {   // the circles must be calibrated, not just loose
            CHECK(c50 > 0.42 && c50 < 0.58, "%s: %.0f %% inside r50, not about 50 %%", R.name, 100 * c50);
            CHECK(c95 > 0.89 && c95 < 0.99, "%s: %.0f %% inside r95, not about 95 %%", R.name, 100 * c95);
        }
    }
    if (R.A.an >= 30) {
        const double a50 = (double)R.A.a50 / R.A.an, a95 = (double)R.A.a95 / R.A.an;
        CHECK(a50 > 0.25 && a50 < 0.85, "%s: %.0f %% inside the 50 %% area", R.name, 100 * a50);
        CHECK(a95 > 0.75, "%s: %.0f %% inside the 95 %% area", R.name, 100 * a95);
        if (calibrated) {
            CHECK(a50 > 0.40 && a50 < 0.60, "%s: %.0f %% inside the 50 %% area, not about 50 %%", R.name, 100 * a50);
            CHECK(a95 > 0.85, "%s: %.0f %% inside the 95 %% area", R.name, 100 * a95);
        }
    }
}
}  // namespace

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    Row a{"a) three weather models, one biased 3 m/s (ascent missed)", {}, false};
    Row b{"b) front in the lowest km, near-ground forecast at 0.8 m/s", {}, false};
    Row c{"c) ascent missed, wind bank with a flight 1 h earlier, 20..30 km away", {}, false};
    Row d{"d) climbing with a burst timer", {}, true};
    Row e{"e) climbing, site history of 5 flights", {}, true};

    for (int k = 0; k < kFlights; k++) {   // a
        const unsigned seed = 20000 + k;
        sim::Scenario sc; sc.missAscent = true;
        const sim::Flight F = sim::makeFlight(seed, sc);
        std::mt19937 g(seed * 31u + 5u);
        std::uniform_real_distribution<double> U(0, 1);
        const double brg = 2 * sim::kPi * U(g);
        ForecastWinds m0 = F.modelForecast(1.5 + 1.5 * U(g), 0, 0, seed + 101), m1 = F.modelForecast(1.5 + 1.5 * U(g), 0, 0, seed + 102),
                      m2 = F.modelForecast(1.5 + 1.5 * U(g), 3.0 * std::sin(brg), 3.0 * std::cos(brg), seed + 103);
        m0.source = "model 1"; m1.source = "model 2"; m2.source = "model 3 (biased)";
        const ForecastWinds all = combineModels({m0, m1, m2}, nullptr);
        SondePredictEnv e40, e55;
        e40.ground = demOf(F); e40.forecast = &m0;   // 4.0: one model, sigma 2.5
        e55.ground = demOf(F); e55.forecast = &all;
        descend(F, seed, e40, e55, a.A);
    }
    for (int k = 0; k < kFlights; k++) {   // b
        const unsigned seed = 20100 + k;
        sim::Scenario sc; sc.front = true;
        const sim::Flight F = sim::makeFlight(seed, sc);
        const ForecastWinds fc = F.forecast(2.0, seed + 99), ng = F.nearGroundForecast(0.8, seed + 77);
        const ForecastWinds with = combineModels({fc}, &ng, 1.0, 2.5, 0.8);
        SondePredictEnv e40, e55;
        e40.ground = demOf(F); e40.forecast = &fc;
        e55.ground = demOf(F); e55.forecast = &with;
        descend(F, seed, e40, e55, b.A);
    }
    for (int k = 0; k < kFlights; k++) {   // c
        const unsigned seed = 20200 + k;
        sim::Scenario sc; sc.missAscent = true;
        const sim::Flight F = sim::makeFlight(seed, sc);
        std::mt19937 g(seed * 17u + 3u);
        std::uniform_real_distribution<double> U(0, 1);
        const sim::Flight E = sim::makeFlightLater(F, -3600, 20 + 10 * U(g), seed + 5);
        SondeLandTracker te;
        for (const sim::Frame& f : E.frames) te.addFix(f.t, f.lat, f.lon, f.alt, f.tempC);
        WindBank bank;
        bank.put("earlier", te.ascentWinds(200), te.descentWinds(200));
        const ForecastWinds fc = F.forecast(2.0, seed + 99);
        SondePredictEnv e40, e55;
        e40.ground = demOf(F); e40.forecast = &fc;
        e55.ground = demOf(F); e55.forecast = &fc; e55.bank = &bank; e55.serial = "target";
        descend(F, seed, e40, e55, c.A);
    }
    for (int k = 0; k < kFlights; k++) {   // d
        const unsigned seed = 20300 + k;
        {
            sim::Scenario sc;
            std::mt19937 g(seed * 7u + 3u);
            sc.killAfterS = std::uniform_real_distribution<double>(3000, 5400)(g);   // 50 to 90 minutes: often before the balloon's own burst
            climb(sim::makeFlight(seed, sc), seed, sc.killAfterS, nullptr, "timer", d.A);
        }
    }
    for (int k = 0; k < kFlights; k++) {   // e
        const unsigned seed = 20400 + k;
        // one atmosphere; the site flies one kind of balloon: its burst and fall rate come from a site distribution (mean differs from the
        // settings), and the 5 earlier flights and the target each draw theirs independently from it (burst sd 1.8 km, fall rate sd 8 %)
        const sim::Flight base = sim::makeFlight(seed, sim::Scenario());
        std::mt19937 g(seed * 13u + 11u);
        std::uniform_real_distribution<double> U(0, 1);
        std::normal_distribution<double> N(0, 1);
        const double siteBurst = 23000 + 6000 * U(g), siteK = 5.5 + 1.0 * U(g);
        auto drawB = [&] { return std::min(34000.0, std::max(18000.0, siteBurst + 1800 * N(g))); };
        auto drawK = [&] { return std::max(3.0, siteK * (1 + 0.08 * N(g))); };
        SondeSite site;
        for (int h = 1; h <= 5; h++) { const double hb = drawB(), hk = drawK(); learn(sim::makeFlightLater(base, -21600.0 * h, 0, seed * 10 + h, hb, hk), site); }
        const double tb = drawB(), tk = drawK();
        const sim::Flight F = sim::makeFlightLater(base, 0, 0, seed * 10 + 9, tb, tk);
        climb(F, seed, 0, &site, "site", e.A);
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    for (const Row* R : {&a, &b, &c, &d, &e}) printRow(*R);
    printf("\nrun time %.1f s\n", secs);
    check(a, {1, 2}, -1);
    check(b, {1, 2}, -1);
    check(c, {1, 2}, 0.5);
    check(d, {5, 10}, 0.5, true);   // the timer circles are calibrated: about 50 % inside r50, 95 % inside r95
    check(e, {5, 10}, 0.9);
    CHECK(secs < 120, "run time %.0f s", secs);
    return testSummary("sonde_predict_harness55");
}
