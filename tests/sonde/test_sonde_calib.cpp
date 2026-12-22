// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Landing spread self-calibration (dect2/sonde/sonde_calib.h): the band lookup, the spread factor from flights whose error is twice the
// 50 % radius, too few flights, a landing that is not yet down, save / load, the 100 flight limit and scoring once per serial.
#include "dect2/sonde/sonde_calib.h"
#include <cmath>
#include <cstdio>
#include <string>
#include "../common/test_util.h"
using namespace dect2;

namespace {
const double kLat0 = 47.0, kLon0 = 8.0, kMPerDeg = 111195.0;
SondePrediction pred(double r50) {
    SondePrediction p;
    p.valid = true; p.hasSpread = true; p.lat = kLat0; p.lon = kLon0; p.r50M = r50; p.r95M = 3 * r50;
    return p;
}
// one flight with a prediction at 5 km (and 10 km only when with10), landing errM north of it
bool flight(SondeCalib& c, const std::string& serial, double errM, double r50 = 100) {
    c.note(serial, 5000, pred(r50));
    return c.landed(serial, kLat0 + errM / kMPerDeg, kLon0, 20, -1, 0);
}
}  // namespace

int main() {
    CHECK(SondeCalib::bandFor(5000) == 1 && SondeCalib::bandFor(4800) == 1 && SondeCalib::bandFor(10000) == 0, "band at or below its height");
    CHECK(SondeCalib::bandFor(100) == 5 && SondeCalib::bandFor(1300) == -1 && SondeCalib::bandFor(20000) == -1, "band gaps: %d %d", SondeCalib::bandFor(1300), SondeCalib::bandFor(20000));

    // 20 flights, error 2 x r50 at 5 km
    SondeCalib c;
    for (int i = 0; i < 20; i++) CHECK(flight(c, "S" + std::to_string(i), 200), "flight %d scored", i);
    const double f5 = c.spreadFactor(5000);
    CHECK(f5 > 1.8 && f5 < 2.2, "factor at 5 km %.3f", f5);
    CHECK(c.spreadFactor(10000) == 1.0, "no data at 10 km: %.3f", c.spreadFactor(10000));
    const SondeCalib::BandStat s = c.stat(1);
    CHECK(s.n == 20 && std::fabs(s.medianErrM - 200) < 2 && s.in50 == 0 && s.in95 == 1, "stat n %d med %.1f in50 %.2f in95 %.2f", s.n, s.medianErrM, s.in50, s.in95);

    // save -> load gives the same stat
    SondeCalib d;
    CHECK(d.load(c.save()), "load");
    const SondeCalib::BandStat t = d.stat(1);
    CHECK(t.n == s.n && std::fabs(t.medianErrM - s.medianErrM) < 0.01 && t.in50 == s.in50 && t.in95 == s.in95, "stat after load n %d med %.2f", t.n, t.medianErrM);
    CHECK(std::fabs(d.spreadFactor(5000) - f5) < 1e-6, "factor after load");
    CHECK(!d.load("junk\nF 1 2\n"), "unknown and short lines ignored");
    CHECK(d.stat(1).n == 20, "failed load keeps the flights");

    // 4 flights: not enough
    SondeCalib e;
    for (int i = 0; i < 4; i++) flight(e, "E" + std::to_string(i), 200);
    CHECK(e.spreadFactor(5000) == 1.0, "4 flights: %.3f", e.spreadFactor(5000));

    // clamps
    SondeCalib g, h;
    for (int i = 0; i < 6; i++) { flight(g, "G" + std::to_string(i), 5000); flight(h, "H" + std::to_string(i), 1); }
    CHECK(g.spreadFactor(5000) == 3.0 && h.spreadFactor(5000) == 0.5, "clamp %.2f %.2f", g.spreadFactor(5000), h.spreadFactor(5000));

    // still in the air: not scored; scored once when down; again: no
    SondeCalib k;
    k.note("A", 5000, pred(100));
    CHECK(!k.landed("A", kLat0, kLon0, 400, -5, 0), "agl 400 m, falling: not scored");
    CHECK(k.landed("A", kLat0, kLon0, 400, -5, 60), "still for 60 s: scored");
    CHECK(!k.landed("A", kLat0, kLon0, 10, 0, 100), "scored twice counts once");
    CHECK(k.stat(1).n == 1, "n %d", k.stat(1).n);
    CHECK(!k.landed("none", kLat0, kLon0, 10, 0, 100), "unknown serial");
    SondePrediction nospread = pred(100); nospread.hasSpread = false;
    k.note("B", 5000, nospread);
    CHECK(!k.landed("B", kLat0, kLon0, 10, 0, 100), "prediction without spread is not kept");

    // the first prediction per band is kept
    SondeCalib m;
    m.note("F", 5000, pred(100));
    SondePrediction later = pred(100); later.lat = kLat0 + 0.01;
    m.note("F", 4900, later);
    m.landed("F", kLat0, kLon0, 10, 0, 0);
    CHECK(m.stat(1).n == 1 && m.stat(1).medianErrM < 1, "first kept: %.1f", m.stat(1).medianErrM);

    // 101 flights: the last 100
    SondeCalib z;
    for (int i = 0; i < 101; i++) flight(z, "Z" + std::to_string(i), 200);
    CHECK(z.stat(1).n == 100, "101 flights: n %d", z.stat(1).n);

    // closed loop: the app gives note() the radii BEFORE the spread factor and scales each new prediction by the factor, so the factor
    // must settle at the true error / unscaled r50 (2.0), not drift back toward 1
    {
        SondeCalib loop;
        for (int i = 0; i < 30; i++) {
            const double scale = loop.spreadFactor(5000);
            const double r50Unscaled = 100;
            SondePrediction shown = pred(r50Unscaled * scale);   // what the user saw: radii with the factor applied
            const std::string ser = "L" + std::to_string(i);
            SondePrediction kept = pred(shown.r50M / scale);     // what the app passes to note(): divided by the scale used
            kept.r95M = shown.r95M / scale;
            loop.note(ser, 5000, kept);
            loop.landed(ser, kLat0 + 2 * r50Unscaled / kMPerDeg, kLon0, 20, -1, 0);
        }
        const double f = loop.spreadFactor(5000);
        CHECK(f > 1.8 && f < 2.2, "closed loop factor after 30 flights %.3f", f);
    }

    return testSummary("sonde_calib");
}
