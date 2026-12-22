// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde map overlay (dect2/sonde/sonde_map_overlay.h, sonde_chase.h): the launch sites in view with their names, a learned site
// hiding the known one it sits on, the station and the chase car with the callsign, a view across the 180 degree line, the thinning when
// zoomed out; the chase GPS lines (NMEA GGA with altitude, RMC, no fix, a bad checksum; gpsd TPV).
#include "dect2/sonde/sonde_map_overlay.h"
#include "dect2/sonde/sonde_chase.h"
#include "../common/test_util.h"
#include <cmath>
#include <string>
using namespace dect2;

static const SondeMapMark* find(const std::vector<SondeMapMark>& v, SondeMapMark::Kind k, const std::string& label) {
    for (const auto& m : v) if (m.kind == k && m.label == label) return &m;
    return nullptr;
}

static void testMarks() {
    KnownSondeSites known;
    SondeMapBox de; de.south = 47; de.north = 55; de.west = 5.5; de.east = 15.5;   // Germany
    SondeMapStation none;
    auto v = sondeMapMarks(de, &known, {}, none);
    const char* expect[] = {"Bergen", "Lindenberg", "Idar-Oberstein", "Meppen", "Essen-Bredeney", "Stuttgart/Schnarrenberg", "Hohenpeissenberg", "Greifswald", "Norderney", "Schleswig"};
    for (const char* e : expect) CHECK(find(v, SondeMapMark::KnownSite, e), "known site %s in view", e);
    for (const auto& m : v) CHECK(m.lat >= 47 && m.lat <= 55 && m.lon >= 5.5 && m.lon <= 15.5, "only sites in the box (%s)", m.label.c_str());
    // a learned site at Bergen hides the known Bergen and shows with its own name and launches
    SondeSite l; l.id = 1; l.name = "Bergen"; l.lat = 52.83; l.lon = 9.95; l.launches = 7;
    SondeMapStation me; me.set = true; me.lat = 52.40; me.lon = 9.70; me.label = "DL1ABC";
    v = sondeMapMarks(de, &known, {l}, me);
    CHECK(find(v, SondeMapMark::LearnedSite, "Bergen") && find(v, SondeMapMark::LearnedSite, "Bergen")->launches == 7 && !find(v, SondeMapMark::KnownSite, "Bergen"), "learned Bergen replaces the known one");
    CHECK(find(v, SondeMapMark::Station, "DL1ABC"), "my station with the callsign");
    me.live = true; me.label = "";
    v = sondeMapMarks(de, &known, {l}, me);
    CHECK(find(v, SondeMapMark::ChaseCar, "My station") && !find(v, SondeMapMark::Station, "My station"), "a live GPS position is the chase car");
    me.lat = 40; v = sondeMapMarks(de, &known, {l}, me);
    for (const auto& m : v) CHECK(m.kind != SondeMapMark::ChaseCar, "station outside the view is not drawn");
    // across the 180 degree line: Shemya (174.1 E) and a user site at 170 W
    known.addUserText("Dateline test; 52.0; -170.0\n");
    SondeMapBox dl; dl.south = 45; dl.north = 60; dl.west = 170; dl.east = -165;
    v = sondeMapMarks(dl, &known, {}, none);
    CHECK(find(v, SondeMapMark::KnownSite, "Dateline test") && find(v, SondeMapMark::KnownSite, "Shemya AFB"), "both sides of the 180 degree line (%zu marks)", v.size());
    // zoomed out to the world: thinned evenly, user sites first
    SondeMapBox world;
    v = sondeMapMarks(world, &known, {}, none, 100);
    CHECK(v.size() == 100 && v[0].label == "Dateline test", "the world view is thinned to 100 (%zu)", v.size());
    v = sondeMapMarks(world, &known, {}, none, 5000);
    CHECK(v.size() == known.all().size(), "unthinned: every site (%zu of %zu)", v.size(), known.all().size());
    CHECK(sondeMapMarks(de, nullptr, {l}, none).size() == 1, "known sites off: only the learned one");
}

static void testChase() {
    ChaseFix f;
    CHECK(chase::nmeaLine("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n", f, 10) && f.valid && std::fabs(f.lat - 48.1173) < 1e-4 && std::fabs(f.lon - 11.5166667) < 1e-6 && f.hasAlt && f.altM == 545.4 && f.sats == 8 && f.steadyT == 10, "GGA with altitude");
    ChaseFix r;
    CHECK(chase::nmeaLine("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A", r, 11) && r.valid && !r.hasAlt && std::fabs(r.lat - 48.1173) < 1e-4, "RMC");
    ChaseFix n;
    CHECK(chase::nmeaLine("$GPRMC,123519,V,,,,,,,230394,,*33", n, 12) && !n.valid, "RMC without a fix");
    CHECK(!chase::nmeaLine("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48", n, 13) && !n.valid, "a bad checksum is ignored");
    ChaseFix g;
    CHECK(chase::gpsdLine("{\"class\":\"TPV\",\"device\":\"/dev/ttyACM0\",\"mode\":3,\"lat\":52.81,\"lon\":9.92,\"altMSL\":71.5,\"alt\":118.0}", g, 20) && g.valid && g.altM == 71.5 && g.hasAlt, "gpsd TPV, 3D: altMSL");
    ChaseFix g2;
    CHECK(chase::gpsdLine("{\"class\":\"TPV\",\"mode\":2,\"lat\":52.81,\"lon\":9.92,\"alt\":118.0}", g2, 21) && g2.valid && !g2.hasAlt, "gpsd 2D fix: no altitude");
    ChaseFix g3;
    CHECK(chase::gpsdLine("{\"class\":\"TPV\",\"mode\":1}", g3, 22) && !g3.valid, "gpsd mode 1: no fix");
    CHECK(!chase::gpsdLine("{\"class\":\"SKY\"}", g3, 23) && !chase::gpsdLine("not json", g3, 23), "other gpsd reports are not positions");
}

int main() {
    testMarks();
    testChase();
    return testSummary("sonde_map_overlay");
}
