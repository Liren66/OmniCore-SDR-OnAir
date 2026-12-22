// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #969: the band plan's bars over the spectrum and the waterfall (app/bandplan/band_bars.h) and the band colour of the plan files
// (dect2/bandplan: "color" in JSON, a color column in CSV): which bars are in view and in what order, the band under the mouse, one colour per
// service, a file's own colour, and that a bad colour is refused with a message while a plan without colours reads as before.
#include "../../app/bandplan/band_bars.h"
#include "dect2/bandplan/bandplan.h"
#include <cmath>
#include <cstdio>
#include <set>

static int gFail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); gFail++; } } while (0)

static bandbars::Src S(double loMhz, double hiMhz, const char* name, const char* svc) {
    bandbars::Src s; s.loHz = loMhz * 1e6; s.hiHz = hiMhz * 1e6; s.name = name; s.service = svc; return s;
}

int main() {
    namespace bp = dect2::bandplan;
    {   // one colour per service, all different; an unknown service is "other"
        std::set<unsigned> seen;
        for (const char* s : {"tv", "fm", "dab", "am", "air", "pmr", "marine", "ham", "ism", "other"}) seen.insert(bandbars::serviceColour(s));
        CHECK(seen.size() == 10);
        CHECK(bandbars::serviceColour("nonsense") == bandbars::serviceColour("other"));
        bandbars::Src t = S(470, 694, "UHF TV", "tv"), u = S(174, 230, "VHF TV", "tv");
        CHECK(bandbars::colourOf(t) == bandbars::colourOf(u));   // the same service shows in the same colour (the issue: colours followed no system)
        t.ownColour = true; t.rgb = 0x123456;
        CHECK(bandbars::colourOf(t) == 0x123456);
    }
    {   // every band in view is a bar, clipped to the view, the widest drawn first; bands outside are left out
        const std::vector<bandbars::Src> src = {S(144, 146, "2 m", "ham"), S(87.5, 108, "FM", "fm"), S(118, 137, "Airband", "air"),
                                                S(144.8, 144.8, "empty", "ham"), S(100, 101, "local", "other")};
        const auto v = bandbars::inView(src, 95, 145);
        CHECK(v.size() == 4);
        if (v.size() == 4) {
            CHECK(v[0].src == 1 && v[1].src == 2 && v[2].src == 0 && v[3].src == 4);   // 20.5, 19, 2, 1 MHz wide
            CHECK(std::fabs(v[0].loMhz - 95) < 1e-9 && std::fabs(v[0].hiMhz - 108) < 1e-9);   // clipped to the view
            CHECK(std::fabs(v[2].hiMhz - 145) < 1e-9);
            CHECK(v[0].rgb == bandbars::serviceColour("fm") && v[2].rgb == bandbars::serviceColour("ham"));
        }
        CHECK(bandbars::inView(src, 200, 300).empty());
        CHECK(bandbars::inView(src, 100, 100).empty());   // no width, no bars
        // the band under the mouse: the narrowest that holds the frequency, -1 between bands
        CHECK(bandbars::at(src, 100.5) == 4);
        CHECK(bandbars::at(src, 90) == 1);
        CHECK(bandbars::at(src, 112) == -1);
        CHECK(bandbars::at(src, 144.8) == 0);   // a band with no width is never picked
    }
    {   // the colour helper of the plan files
        unsigned rgb = 0;
        CHECK(bp::parseColour("#3a7bd5", rgb) && rgb == 0x3a7bd5);
        CHECK(bp::parseColour("FFAA00", rgb) && rgb == 0xffaa00);
        CHECK(!bp::parseColour("#3a7bd", rgb) && !bp::parseColour("red", rgb) && !bp::parseColour("#3a7bdz", rgb) && !bp::parseColour("", rgb));
    }
    {   // JSON: "color" is read, kept as #rrggbb, written back; a band without one has none (its service's colour is used)
        const std::string j = R"({"format": "onair-bandplan-1", "name": "Colours", "bands": [
            {"name": "20 m", "service": "ham", "start_hz": 14000000, "end_hz": 14350000, "color": "#FF8800"},
            {"name": "FM", "service": "fm", "start_hz": 87500000, "end_hz": 108000000, "step_hz": 100000}]})";
        bp::Plan p; std::string err;
        CHECK(bp::parseJson(j, p, err));
        CHECK(p.bands.size() == 2 && p.bands[0].colour == "#ff8800" && p.bands[1].colour.empty());
        bp::Plan q; std::string e2;
        CHECK(bp::parseJson(bp::toJson(p), q, e2) && q.bands.size() == 2 && q.bands[0].colour == "#ff8800" && q.bands[1].colour.empty());
        bp::Plan r; std::string e3;
        CHECK(bp::parseCsv(bp::toCsv(p), r, e3) && r.bands.size() == 2 && r.bands[0].colour == "#ff8800" && r.bands[1].colour.empty());
    }
    {   // CSV: a color (or colour) column
        const std::string c = "# name: Csv colours\nband,service,start_mhz,end_mhz,colour\n2 m,ham,144,146,00aa55\n70 cm,ham,430,440,\n";
        bp::Plan p; std::string err;
        CHECK(bp::parseCsv(c, p, err));
        CHECK(p.bands.size() == 2 && p.bands[0].colour == "#00aa55" && p.bands[1].colour.empty());
    }
    {   // a bad colour is refused, and the message names the band and the field
        const std::string j = R"({"name": "Bad", "bands": [{"name": "20 m", "service": "ham", "start_hz": 14000000, "end_hz": 14350000, "color": "orange"}]})";
        bp::Plan p; std::string err;
        CHECK(!bp::parseJson(j, p, err));
        CHECK(err.find("20 m") != std::string::npos && err.find("color") != std::string::npos);
    }
    {   // the built-in plans still read, none of them sets a colour, and every band gets a bar colour from its service
        const auto& plans = bp::builtinPlans();
        CHECK(!plans.empty());
        size_t bands = 0;
        for (const bp::Plan& p : plans) for (const bp::Band& b : p.bands) { bands++; CHECK(b.colour.empty()); }
        CHECK(bands > 100);
    }
    std::printf(gFail ? "%d failure(s)\n" : "band bars: all passed\n", gFail);
    return gFail ? 1 : 0;
}
