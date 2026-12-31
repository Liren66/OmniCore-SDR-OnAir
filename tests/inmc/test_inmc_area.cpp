// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Inmarsat-C warning areas: the written SafetyNET address forms and the positions, circles and polygons read from a message text. The texts
// are made up; the expected values are worked out by hand.
#include "dect2/inmc/inmc_area.h"
#include "dect2/inmc/inmc_pkt.h"
#include <cmath>
#include <cstring>
#include <random>
using namespace dect2;
using namespace dect2::inmc;
#include "../common/test_util.h"

struct Want { int kind; size_t n; double lat, lon, radius; };

static void expect(const char* text, std::vector<Want> w) {
    const auto a = areasFromText(text);
    CHECK(a.size() == w.size(), "%zu areas, want %zu: %s", a.size(), w.size(), text);
    for (size_t i = 0; i < a.size() && i < w.size(); i++) {
        const InmcArea& g = a[i];
        CHECK(g.kind == w[i].kind && g.points.size() == w[i].n, "kind %d with %zu points: %s", g.kind, g.points.size(), text);
        if (g.points.empty()) continue;
        CHECK(std::fabs(g.points[0].lat - w[i].lat) < 1e-4 && std::fabs(g.points[0].lon - w[i].lon) < 1e-4, "at %.5f %.5f: %s", g.points[0].lat, g.points[0].lon, text);
        CHECK(std::fabs(g.radiusNm - w[i].radius) < 1e-4, "radius %.4f: %s", g.radiusNm, text);
    }
}

int main() {
    InmcArea a;
    CHECK(areaFromAddressCode("60N010W30025", a) && a.kind == 3 && a.points[0].lat == 60 && a.points[0].lon == -10 && a.northDeg == 30 && a.eastDeg == 25, "rectangle");
    CHECK(areaFromAddressCode("56S034E035", a) && a.kind == 2 && a.points[0].lat == -56 && a.points[0].lon == 34 && a.radiusNm == 35, "circle");
    CHECK(areaFromAddressCode("10S170E20030", a) && a.points[0].lon == 170 && a.eastDeg == 30, "rectangle over the 180 meridian");
    for (const char* bad : {"04", "1143", "91N010W035", "10N181E035", "10N010E000", "80N010E20010", "60N010W3002", "60X010W035", "A0N010W035", ""})
        CHECK(!areaFromAddressCode(bad, a), "accepted %s", bad);

    const double la = 34 + 12.5 / 60, lo = 23 + 45.0 / 60, la0 = 34.2, lo0 = 23.75;
    expect("BUOY ADRIFT IN 34-12.5N 023-45.0E.", {{1, 1, la, lo, 0}});
    expect("WRECK AT 3412.5N 02345.0E MARKED", {{1, 1, la, lo, 0}});
    expect("LIGHT UNLIT 34-12N 023-45E", {{1, 1, la0, lo0, 0}});
    expect("3412N 02345E", {{1, 1, la0, lo0, 0}});
    expect("POSITION 34-12-30S 023-45-00W.", {{1, 1, -(34 + 12.5 / 60), -lo, 0}});
    expect("IN 34 12.5 N 023 45.0 E", {{1, 1, la, lo, 0}});
    expect("LAT 34-12.5N LONG 023-45.0E", {{1, 1, la, lo, 0}});
    expect("LAT. 34-12.5 NORTH, LON. 023-45.0 EAST", {{1, 1, la, lo, 0}});
    expect("N34-12.5 E023-45.0", {{1, 1, la, lo, 0}});
    expect("VESSEL ADRIFT 34.5N/023.25E", {{1, 1, 34.5, 23.25, 0}});
    expect("GALE CENTRED 10N 060E MOVING WEST", {{1, 1, 10, 60, 0}});
    expect("TUG AT 56N034W035", {{2, 1, 56, -34, 35}});
    expect("AREA 60N010W30025 AFFECTED", {{3, 1, 60, -10, 0}});
    expect("FIRING WITHIN 5 MILES OF 34-12N 023-45E.", {{2, 1, la0, lo0, 5}});
    expect("SURVEY WITHIN A RADIUS OF 10 KM OF 34-12N 023-45E", {{2, 1, la0, lo0, 10 / 1.852}});
    expect("MINE SIGHTED 34-12N 023-45E RADIUS 3 NM. KEEP CLEAR.", {{2, 1, la0, lo0, 3}});
    expect("WIDE BERTH, 500M RADIUS AROUND 34-12N 023-45E", {{2, 1, la0, lo0, 500.0 / 1852}});
    expect("WITHIN 2 MILES OF 34-12N 023-45E AND 35-00N 024-00E.", {{2, 1, la0, lo0, 2}, {2, 1, 35, 24, 2}});
    expect("GUNNERY IN AREA BOUNDED BY 10-00N 050-00E, 11-00N 050-00E, 11-00N 051-00E AND 10-00N 051-00E.", {{4, 4, 10, 50, 0}});
    expect("AREAS BOUNDED BY\r\nA. 10-00S 179-00E\r\nB. 11-00S 179-00W\r\nC. 12-00S 179-30E\r\nD. 10-00S 179-00E\r\n", {{4, 3, -10, 179, 0}});
    expect("RIGS AT 25-10N 053-20E, 25-12N 053-22E.", {{1, 1, 25 + 10 / 60.0, 53 + 20 / 60.0, 0}, {1, 1, 25.2, 53 + 22 / 60.0, 0}});
    expect("WITHIN 2 MILES OF TRACKLINE JOINING 34-12N 023-45E AND 35-00N 024-00E", {{1, 1, la0, lo0, 0}, {1, 1, 35, 24, 0}});
    expect("00-00N 180-00W", {{1, 1, 0, -180, 0}});

    for (const char* none : {"NAVAREA IX 123/26. 311200 UTC DEC 26.", "CANCEL THIS MESSAGE 020600Z JAN 27", "CONTACT MRCC ON +971 4 2345 6789 OR 505 123456",
                             "WIND N 5 E 6, SEA 2 TO 3 M. VISIBILITY 5 NM", "SOUTH OF 30N AND EAST OF 050E", "99-00N 023-45E", "34-72N 023-45E", "34-12N 190-00E",
                             "MMSI 235012345 CALL SIGN 9V1234 SPEED 12 S 14 KNOTS", "MORE THAN 200 MILES FROM THE COAST WITHIN 24 HOURS", "1234 5678 9012", ""})
        expect(none, {});

    // bounds: a flood of positions, a text past the limit, random bytes
    std::string many;
    for (int i = 0; i < 1000; i++) many += "34-12N 023-45E ";
    CHECK(areasFromText(many).size() == 32, "%zu areas", areasFromText(many).size());
    // 64 are read; the last repeats the first and closes the ring
    const auto ring = areasFromText("BOUNDED BY " + many);
    CHECK(ring.size() == 1 && ring[0].points.size() == 63, "polygon of %zu", ring.empty() ? 0 : ring[0].points.size());
    CHECK(areasFromText(std::string(20000, ' ') + "34-12N 023-45E").empty(), "read past the limit");
    std::mt19937 rng(1);
    const char* set = "0123456789 -.NSEW,\nWITHINRADUSOFBM";
    size_t bad = 0;
    for (int t = 0; t < 2000; t++) {
        std::string s;
        for (int i = 0; i < 400; i++) s += t % 2 ? (char)(rng() & 255) : set[rng() % std::strlen(set)];
        for (const auto& g : areasFromText(s))
            for (const auto& p : g.points) bad += std::fabs(p.lat) > 90 || std::fabs(p.lon) > 180;
    }
    CHECK(bad == 0, "%zu impossible points from random text", bad);

    // the parser puts the areas into the message's record
    EgcPacket e;
    e.address.assign((size_t)addressLength(e.service), 0x11);
    const char* text = "DREDGING WITHIN 2 MILES OF 25-34.2N 056-24.6E.";
    e.payload.assign(text, text + std::strlen(text));
    uint8_t f[kFrameBytes] = {};
    const auto bb = buildBulletinBoard(BulletinBoard()), pk = buildEgc(e);
    std::memcpy(f, bb.data(), bb.size());
    std::memcpy(f + bb.size(), pk.data(), pk.size());
    FrameParser fp;
    fp.parseFrame(f, 0);
    InmcTelemetry t;
    fp.fill(t);
    CHECK(t.messages.size() == 1 && t.messages[0].areas.size() == 1 && t.messages[0].areas[0].kind == 2 && t.messages[0].areas[0].radiusNm == 2, "record");
    return testSummary("inmc_area");
}
