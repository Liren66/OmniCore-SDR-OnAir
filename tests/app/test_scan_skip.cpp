// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #971: the scan skip list (app/scan/scan_list.h, used by the Scan view's memory scan and the General screen's Scan bar): a skipped frequency or
// range is never stopped on in a memory scan or a band scan, a skipped priority entry is not visited, a list where everything is skipped does not
// start, and the saved text (scanSkip, the same format as Whole span's) gives the same list back.
#include "../../app/general/general_scan.h"
#include "dect2/engine/wide_modes.h"
#include <cmath>
#include <cstdio>

static int gFail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); gFail++; } } while (0)

static bool same(double a, double b) { return std::fabs(a - b) < 1e-6; }
static scanlist::Entry E(double mhz, bool prio = false) { scanlist::Entry e; e.mhz = mhz; e.mode = "nfm"; e.dwellSec = 1; e.priority = prio; return e; }

// the channels visited in `secs` seconds of a quiet scan (0.1 s frames), the first one included
static std::vector<double> visits(scanlist::Machine& m, double& now, double secs) {
    std::vector<double> v{m.target().mhz};
    const double end = now + secs;
    while (now < end) { now += 0.1; if (m.tick(now, true, false)) v.push_back(m.target().mhz); }
    return v;
}
static bool has(const std::vector<double>& v, double mhz) { for (double f : v) if (same(f, mhz)) return true; return false; }

int main() {
    {   // the rule itself: a range with its edges, one frequency within the tolerance only
        const std::vector<std::pair<double, double>> z{{446.0e6, 446.2e6}, {145.5e6, 145.5e6}};
        CHECK(scanlist::inSkipList(z, 446.0, 0) && scanlist::inSkipList(z, 446.1, 0) && scanlist::inSkipList(z, 446.2, 0));
        CHECK(!scanlist::inSkipList(z, 446.2125, 0));
        CHECK(scanlist::inSkipList(z, 145.5004, 500) && !scanlist::inSkipList(z, 145.5125, 500));
        CHECK(!scanlist::inSkipList({}, 100, 1e6));
    }
    {   // memory scan: skipped entries are never visited, the others still are
        scanlist::Machine m; m.hangSec = 0; m.prioritySec = 0; m.settleSec = 0;
        m.list = {E(100), E(145.5), E(446.1), E(150)};
        m.skipHz = {{145.5e6, 145.5e6}, {446.0e6, 446.2e6}};
        double now = 0;
        CHECK(m.start(now));
        const auto v = visits(m, now, 10);
        CHECK(has(v, 100) && has(v, 150));
        CHECK(!has(v, 145.5) && !has(v, 446.1));
    }
    {   // band scan: the steps inside a skipped range and a skipped channel (half a step around it) are left out
        scanlist::Machine m; m.hangSec = 0; m.prioritySec = 0; m.settleSec = 0; m.useBand = true;
        m.band.startMhz = 446.0; m.band.stopMhz = 446.2; m.band.stepKhz = 25; m.band.dwellSec = 1;
        m.skipHz = {{446.05e6, 446.1e6}, {446.15e6 + 3e3, 446.15e6 + 3e3}};   // a skipped frequency 3 kHz off its 25 kHz channel still takes that channel
        double now = 0;
        CHECK(m.start(now));
        const auto v = visits(m, now, 12);
        CHECK(has(v, 446.0) && has(v, 446.025) && has(v, 446.125) && has(v, 446.175) && has(v, 446.2));
        CHECK(!has(v, 446.05) && !has(v, 446.075) && !has(v, 446.1) && !has(v, 446.15));
    }
    {   // a skipped priority entry is not visited on its schedule either
        scanlist::Machine m; m.hangSec = 0; m.prioritySec = 2; m.settleSec = 0;
        m.list = {E(100), E(101), E(162.4, true)};
        m.skipHz = {{162.4e6, 162.4e6}};
        double now = 0;
        CHECK(m.start(now));
        CHECK(!has(visits(m, now, 10), 162.4));
    }
    {   // everything skipped: nothing to scan
        scanlist::Machine m; m.list = {E(145.5), E(145.525)};
        m.skipHz = {{145.4e6, 145.6e6}};
        CHECK(!m.start(0));
        m.useBand = true; m.band.startMhz = 145.45; m.band.stopMhz = 145.55; m.band.stepKhz = 25;
        CHECK(!m.start(0));
    }
    {   // the General screen's Scan bar passes the list on (genscan::Settings::skipHz)
        genscan::Settings st; st.dwellSec = 1; st.resumeSec = 0; st.priorityOn = false;
        st.skipHz = {{101e6, 101e6}};
        genscan::Scan s;
        genscan::Mem a; a.mhz = 100; a.mode = "nfm";
        genscan::Mem b = a; b.mhz = 101;
        genscan::Mem c = a; c.mhz = 102;
        double now = 0;
        CHECK(s.startMemories({a, b, c}, st, now));
        std::vector<double> v{s.target().mhz};
        while (now < 8) { now += 0.1; if (s.tick(now, true, false)) v.push_back(s.target().mhz); }
        CHECK(has(v, 100) && has(v, 102) && !has(v, 101));
        CHECK(s.startBand(genscan::bandRange(100.975e6, 101.05e6, 25), "nfm", st, now));
        CHECK(!same(s.target().mhz, 101.0));
    }
    {   // the saved text (Settings: scanSkip) gives the same list back
        const std::vector<std::pair<double, double>> z{{145.5e6, 145.5e6}, {446.0e6, 446.2e6}};
        std::vector<std::pair<double, double>> back;
        CHECK(dect2::wideSkipParse(dect2::wideSkipText(z), back));
        CHECK(back.size() == 2 && same(back[0].first, z[0].first) && same(back[1].second, z[1].second));
        CHECK(!dect2::wideSkipParse("145.5, abc", back) && back.size() == 2);   // a bad entry changes nothing
    }
    std::printf(gFail ? "%d failure(s)\n" : "scan skip: all passed\n", gFail);
    return gFail ? 1 : 0;
}
