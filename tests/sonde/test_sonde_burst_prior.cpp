// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Landing predictor 5.5: burst and fall-rate priors (timer, site history), the site's history from tracks, and flights from a site before
// launch. Synthetic data, fixed numbers; no network.
#include "dect2/sonde/sonde_burst_prior.h"
#include "dect2/sonde/sonde_prelaunch.h"
#include <cmath>
#include <cstdio>
#include <vector>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::sondepred;

namespace {
const double kD = 3.14159265358979323846 / 180, kR = 6371000.0;
double distM(double la, double lo, double la2, double lo2) { return std::hypot((lo - lo2) * kD * kR * std::cos(la2 * kD), (la - la2) * kD * kR); }

// a flight: climbs at c m/s to top, bursts, falls with K at sea level (v = K sqrt(rho0 / rho)) to 500 m; one point every 5 s
std::vector<SondeTrackPoint> flight(double lat, double lon, uint32_t t0, double c, double top, double K) {
    std::vector<SondeTrackPoint> v;
    double h = 100, t = t0;
    auto add = [&] { SondeTrackPoint p; p.lat = (float)lat; p.lon = (float)lon; p.altM = (float)h; p.unixT = (uint32_t)t; v.push_back(p); };
    while (h < top) { add(); h += c * 5; t += 5; }
    h = top;
    while (h > 500) { add(); h -= K * std::sqrt(isaDensity(0) / isaDensity(h)) * 5; t += 5; }
    add();
    return v;
}
}  // namespace

int main() {
    {   // the timer caps the burst
        SondeSite none;
        const BurstPrior p = burstPrior(3600, 1.7e9, 10000, 5.0, nullptr, 30000, 5.0);
        CHECK(std::fabs(p.burstM - 28000) < 1 && p.from == "timer", "timer: burst %.0f from %s", p.burstM, p.from.c_str());
        CHECK(std::fabs(p.killUnix - (1.7e9 + 3600)) < 1e-3, "timer: kill time %.0f", p.killUnix);
        // sigma = max(200, 0.04 x 5 m/s x 3600 s) = 720 m
        CHECK(std::fabs(p.burstSigM - 720) < 1e-6, "timer: burst sigma %.1f", p.burstSigM);
        const BurstPrior q = burstPrior(60, 1.7e9, 10000, 5.0, nullptr, 30000, 5.0);   // fires 60 s from now: 10300 m
        CHECK(std::fabs(q.burstM - 10300) < 1, "short timer: %.0f", q.burstM);
        const BurstPrior r = burstPrior(20000, 1.7e9, 10000, 5.0, nullptr, 30000, 5.0);   // the climb would reach 110 km: the settings stay
        CHECK(std::fabs(r.burstM - 30000) < 1 && r.from == "settings", "timer later than the burst: %.0f from %s", r.burstM, r.from.c_str());
        const BurstPrior s = burstPrior(-1, 1.7e9, 10000, 5.0, &none, 29000, 6.5);
        CHECK(s.burstM == 29000 && s.K == 6.5 && s.from == "settings" && s.killUnix == 0, "no timer, no history: the settings");
    }
    {   // site history
        SondeSite st;
        st.burstsM = {31000, 33000, 32000, 30000, 34000};
        BurstPrior p = burstPrior(-1, 0, 0, 0, &st, 30000, 5.0);
        CHECK(std::fabs(p.burstM - 32000) < 1 && p.from == "site", "site bursts: %.0f from %s", p.burstM, p.from.c_str());
        // n=5: sd = sqrt(10e6/4) = 1581.1 > IQR/1.349 = 1482.6; x sqrt(1.2) x 2.776/1.96 = 1581.1 x 1.5515 = 2453.1
        CHECK(std::fabs(p.burstSigM - 2453.1) < 5, "site burst sigma %.0f", p.burstSigM);
        SondeSite two; two.burstsM = {31000, 33000};
        p = burstPrior(-1, 0, 0, 0, &two, 30000, 5.0);
        CHECK(p.burstM == 30000 && p.from == "settings", "two bursts: the settings");
        SondeSite k; k.fallK = {5.0f, 5.5f, 6.0f, 5.2f, 5.8f}; k.climbMs = {5.0f, 5.2f, 4.8f};
        p = burstPrior(-1, 0, 0, 0, &k, 30000, 5.0);
        // sorted 5.0 5.2 5.5 5.8 6.0: IQR/1.349 = 0.6/1.349 = 0.4448 > sd = sqrt(0.68/4) = 0.4123; x 1.5515 = 0.6901; / 5.5 = 0.1255
        CHECK(std::fabs(p.K - 5.5) < 1e-6 && std::fabs(p.kSigRel - 0.1255) < 0.003, "site K %.3f sigma %.3f", p.K, p.kSigRel);
        CHECK(std::fabs(p.climbMs - 5.0) < 1e-6 && p.from == "settings", "site climb %.2f", p.climbMs);
        // the timer uses the measured climb rate (7 m/s), not the site median (5 m/s): 2000 + 1000 s x 7
        p = burstPrior(1000, 0, 2000, 7.0, &k, 30000, 5.0);
        CHECK(std::fabs(p.burstM - 9000) < 1 && p.from == "timer", "timer with the measured climb: %.0f", p.burstM);
        // no measured climb yet: the site median
        p = burstPrior(1000, 0, 2000, 0.0, &k, 30000, 5.0);
        CHECK(std::fabs(p.burstM - 7000) < 1 && p.from == "timer", "timer with the site's climb: %.0f", p.burstM);
    }
    {   // the site's history from tracks
        SondeSites sites;
        SondeInfo s; s.serial = "T1"; s.trackIncluded = true; s.active = false; s.lastHeardS = 600;
        s.track = flight(48.0, 11.0, 1700000000u, 5.0, 30000, 6.0);
        sites.update({s}, 1700000000);
        CHECK(sites.sites().size() == 1, "one site, got %zu", sites.sites().size());
        const SondeSite& st = sites.sites()[0];
        CHECK(st.burstsM.size() == 1 && std::fabs(st.burstsM[0] - 30000) < 100, "burst recorded (%zu)", st.burstsM.size());
        CHECK(st.fallK.size() == 1 && std::fabs(st.fallK[0] - 6.0) < 0.6, "fall K %.2f of 6", st.fallK.empty() ? 0.0 : st.fallK[0]);
        CHECK(st.climbMs.size() == 1 && std::fabs(st.climbMs[0] - 5.0) < 0.5, "climb %.2f of 5", st.climbMs.empty() ? 0.0 : st.climbMs[0]);
        sites.update({s}, 1700000100);   // the same sonde again: once per serial
        CHECK(sites.sites()[0].burstsM.size() == 1, "once per serial");
        // a live sonde: looked at just after the burst, then again when it has come down; one burst, one fall rate
        SondeSites live;
        SondeInfo l; l.serial = "T3"; l.trackIncluded = true; l.active = true; l.lastHeardS = 0;
        l.track = flight(50.0, 8.0, 1700200000u, 5.0, 30000, 6.0);
        const std::vector<SondeTrackPoint> whole = l.track;
        size_t topI = 0;
        for (size_t i = 0; i < whole.size(); i++) if (whole[i].altM > whole[topI].altM) topI = i;
        l.track.resize(topI + 3);   // 2 points down: more than 150 m below the top is not yet reached with 5 s steps of ~30 m... so go on until it is
        while (l.track.back().altM > whole[topI].altM - 160 && l.track.size() < whole.size()) l.track.push_back(whole[l.track.size()]);
        live.update({l}, 1700200000);
        CHECK(live.sites().size() == 1 && live.sites()[0].burstsM.size() == 1 && live.sites()[0].fallK.empty(), "just after the burst: burst only");
        live.update({l}, 1700200010);
        l.track = whole; l.active = false; l.lastHeardS = 300;
        live.update({l}, 1700205000);
        live.update({l}, 1700205100);
        CHECK(live.sites()[0].burstsM.size() == 1 && live.sites()[0].fallK.size() == 1 && std::fabs(live.sites()[0].fallK[0] - 6.0) < 0.6,
              "later: one burst, one fall rate (%zu, %zu)", live.sites()[0].burstsM.size(), live.sites()[0].fallK.size());
        // a sonde still climbing records nothing
        SondeInfo c; c.serial = "T2"; c.trackIncluded = true; c.track = flight(48.0, 11.0, 1700100000u, 5.0, 30000, 6.0);
        c.track.resize(300);
        sites.update({c}, 1700100000);
        CHECK(sites.sites()[0].burstsM.size() == 1, "no burst yet: nothing added");
        // serialize and parse round trip
        const std::string txt = sites.serialize();
        SondeSites back; back.parse(txt);
        CHECK(back.sites().size() == 1 && back.sites()[0].burstsM == st.burstsM && back.sites()[0].fallK.size() == 1 && back.sites()[0].climbMs.size() == 1,
              "round trip keeps the history");
        CHECK(std::fabs(back.sites()[0].fallK[0] - st.fallK[0]) < 1e-3, "fall K survives the text");
        // an older file, no history lines
        SondeSites old; old.parse("S\t1\tSite 1\t48.0\t11.0\t3\t1700000000\nT\t1\t1700000000\nL\t1\t48.1\t11.2\n");
        CHECK(old.sites().size() == 1 && old.sites()[0].burstsM.empty() && old.sites()[0].fallK.empty() && old.sites()[0].climbMs.empty() &&
              old.sites()[0].landings.size() == 1, "older file loads with empty history");
    }
    {   // a flight from the site, before launch
        ForecastWinds F; F.source = "test";
        ForecastWinds::Column c; c.lat = 48.0; c.lon = 11.0; c.times = {1.6e9, 1.8e9};
        std::vector<ForecastWinds::Level> L;
        for (double z = 0; z <= 40000; z += 500) L.push_back({z, 10.0, 0.0});
        c.levels = {L, L}; F.cols.push_back(c);
        SondePredictOpts o; o.members = 0; o.useTerrain = false;
        SondePredictEnv e; e.forecast = &F;
        const double launch = 1.7e9;
        const BurstPrior pr = burstPrior(-1, launch, 300, 0, nullptr, 30000, 5.0);
        const SondePrediction P = predictFromSite(48.0, 11.0, 300, launch, pr, o, e);
        CHECK(P.valid, "valid from the site");
        if (P.valid) {
            const double flightS = P.landUnix - launch, d = distM(P.lat, P.lon, 48.0, 11.0);
            printf("before launch: lands %.1f km east after %.0f s\n", d / 1000, flightS);
            CHECK(P.lon > 11.0 && std::fabs(P.lat - 48.0) < 0.01, "lands east of the site (%.4f, %.4f)", P.lat, P.lon);
            CHECK(std::fabs(d - 10.0 * flightS) < 0.1 * 10.0 * flightS, "distance %.0f m against %.0f m", d, 10.0 * flightS);
            CHECK(P.climbing && P.burstFrom == "settings" && std::fabs(P.burstAltM - 30000) < 1, "burst from the prior: %s %.0f", P.burstFrom.c_str(), P.burstAltM);
            CHECK(std::fabs(P.secondsLeft - flightS) < 1, "seconds count from the launch");
        }
        // the timer
        const BurstPrior tp = burstPrior(3600, launch, 300, 0, nullptr, 30000, 5.0);
        const SondePrediction T = predictFromSite(48.0, 11.0, 300, launch, tp, o, e);
        CHECK(T.valid && T.burstFrom == "timer" && std::fabs(T.burstAltM - (300 + 5.0 * 3600)) < 1, "timer burst %.0f from %s", T.burstAltM, T.burstFrom.c_str());
        // no winds at all
        const SondePrediction N = predictFromSite(48.0, 11.0, 300, launch, pr, o, SondePredictEnv());
        CHECK(!N.valid, "no forecast and no bank: invalid");
        // with the prior the ensemble still runs and stays under the timer
        SondePredictOpts o2 = o; o2.members = 100;
        const SondePrediction E = predictFromSite(48.0, 11.0, 300, launch, tp, o2, e);
        CHECK(E.valid && E.hasSpread && E.r95M > 0, "ensemble with a prior");
        // the timer pins the burst near the timer height: members spread by the 4 % climb-rate uncertainty only (720 m), not 2400 m
        BurstPrior free_ = tp; free_.killUnix = 0; free_.burstSigM = 2400;
        const SondePrediction Wc = predictFromSite(48.0, 11.0, 300, launch, tp, o2, e), Wf = predictFromSite(48.0, 11.0, 300, launch, free_, o2, e);
        auto dists = [](const SondePrediction& p) { std::vector<double> v; for (const auto& m : p.members) v.push_back(distM(m.first, m.second, 48.0, 11.0)); return v; };
        auto meanOf = [](const std::vector<double>& v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0.0 : s / (double)v.size(); };
        auto sdOf = [&](const std::vector<double>& v) { const double m = meanOf(v); double s = 0; for (double x : v) s += (x - m) * (x - m); return v.empty() ? 0.0 : std::sqrt(s / (double)v.size()); };
        const std::vector<double> dc = dists(Wc), df = dists(Wf);
        const double nomD = distM(Wc.lat, Wc.lon, 48.0, 11.0), sdC = sdOf(dc), sdF = sdOf(df);
        printf("timer: nominal %.0f m, member mean %.0f m, spread %.0f m; no timer spread %.0f m\n", nomD, meanOf(dc), sdC, sdF);
        CHECK(dc.size() > 50 && df.size() > 50, "members: %zu, %zu", dc.size(), df.size());
        CHECK(std::fabs(meanOf(dc) - nomD) < 0.05 * nomD, "(a) timer members centred on the nominal: mean %.0f m vs %.0f m", meanOf(dc), nomD);
        CHECK(sdC > 0 && sdC < 0.5 * nomD, "(b) timer spread small but not zero: %.0f m", sdC);
        // timer flights widen their members 1.4x so the landing circles are calibrated (kTimerSpreadWiden in sonde_predict.cpp);
        // before that widening the timer burst still spreads clearly less than a free 2400 m burst
        constexpr double kTimerSpreadWiden = 1.4;
        CHECK(sdF > 1.3 * sdC / kTimerSpreadWiden, "(c) no timer spreads more: %.0f m vs %.0f m before the widening", sdF, sdC / kTimerSpreadWiden);
    }
    return testSummary("sonde_burst_prior");
}
