// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Crossfire level trend: each report is sampled once, the window keeps the newest reports, and a new capture starts the series again.
#include "dect2/rclink/rc_trend.h"
using namespace dect2;
#include "../common/test_util.h"

int main() {
    {
        ReportTrend t(60);
        t.add(2.0, -80.f);
        t.add(2.0, -80.f);                                    // the same report offered again adds nothing
        CHECK(t.size() == 1, "a repeated report is sampled once, got %zu", t.size());
        t.add(4.0, -75.f);
        for (int i = 0; i < 10; i++) t.add(4.0, -75.f);       // the list stands still on the newest report
        CHECK(t.size() == 2, "reports are added once each, got %zu", t.size());
        const auto v = t.values();
        CHECK(v.size() == 2 && v[0] == -80.f && v[1] == -75.f, "levels oldest first");
        t.add(6.0, -70.f);
        CHECK(t.values().back() == -70.f && t.size() == 3, "a new report extends the series");
        t.add(100.0, -60.f);                                  // the first three fell out of the 60 s window
        CHECK(t.size() == 1 && t.values()[0] == -60.f, "the window keeps only the newest reports, got %zu", t.size());
        t.add(1.0, -90.f);                                    // time went back by more than a second: a new capture
        CHECK(t.size() == 1 && t.values()[0] == -90.f, "a new capture starts the series again");
        t.clear();
        CHECK(t.size() == 0, "clear empties the series");
        t.add(1.0, -85.f);                                    // after a clear the first report is taken again
        CHECK(t.size() == 1 && t.values()[0] == -85.f, "a report after clear is sampled");
    }
    {
        RateRing r(10);
        const auto sum = [&](double now) { float s = 0; for (const float v : r.series(now)) s += v; return s; };
        r.count(4.5); r.count(5.1); r.count(4.9);
        CHECK(sum(6.0) == 3 && r.series(5.0).back() == 2, "an event of the second before still counts there, got %.0f", sum(6.0));
        r.count(1.0);
        CHECK(sum(6.0) == 1, "a new capture starts the counts again, got %.0f", sum(6.0));
    }
    return testSummary("crsftrend");
}
