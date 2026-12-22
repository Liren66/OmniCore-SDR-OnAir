// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// ADS-B (#958): which aircraft the map draws as a helicopter (app/adsb/rotorcraft.h).
#include "../../app/adsb/rotorcraft.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using namespace rotor;
    CHECK(isRotorcraft("A7", ""), "category A7 is a helicopter");
    CHECK(isRotorcraft("A7", "B738"), "the received category wins over the database");
    CHECK(!isRotorcraft("A3", "AS50"), "another category received: the airplane icon, whatever the database says");
    CHECK(!isRotorcraft("", ""), "nothing known: the airplane icon");
    CHECK(!isRotorcraft("", "B738") && !isRotorcraft("", "A320"), "airliners stay airplanes");
    CHECK(isRotorcraft("", "AS50") && isRotorcraft("", "ec35") && isRotorcraft("", " A139 "), "helicopter designators without a category");
    CHECK(isRotorcraft("", "H1T") && isRotorcraft("", "H2T") && isRotorcraft("", "H1P"), "Doc 8643 descriptions starting with H");
    CHECK(!isRotorcraft("", "L2J") && !isRotorcraft("", "H1") && !isRotorcraft("", "H1X") && !isRotorcraft("", "HXT"), "not a helicopter description");
    CHECK(rotorcraftByType("", "R44") && !rotorcraftByType("A7", "R44") && !rotorcraftByType("", "C172"), "the details panel says when the type decided");
    std::printf(failures ? "%d failures\n" : "rotorcraft: all ok\n", failures);
    return failures ? 1 : 0;
}
