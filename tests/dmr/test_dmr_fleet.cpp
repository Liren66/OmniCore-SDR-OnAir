// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DMR Tier III fleet numbers (dect2/dmr/dmr_fleet.h, #949): the pairs a user read from their radio programming software, and the edges of
// the ETSI TS 102 361-4 Annex E dialling plan.
#include "dect2/dmr/dmr_fleet.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main() {
    using dect2::dmrFleetText;
    CHECK(dmrFleetText(1048577, true) == "328-20-900");    // from the report
    CHECK(dmrFleetText(1048600, false) == "328-20-223");   // from the report
    CHECK(dmrFleetText(1048577, false) == "328-20-200");
    CHECK(dmrFleetText(0x100001 + 699, false) == "328-20-899");
    CHECK(dmrFleetText(0x100001 + 700, false) == "328-21-200");
    CHECK(dmrFleetText(0x103C29, false) == "328-42-200");   // the second range starts where the formula's own constant says
    CHECK(dmrFleetText(0x103C29 + 349, false) == "328-42-549");
    CHECK(dmrFleetText(0x103C29 + 47 * 350 + 349, false) == "328-89-549");
    CHECK(dmrFleetText(0x103C29 + 48 * 350, false).empty());   // the gap at the end of a prefix
    CHECK(dmrFleetText(0x100001 + 0x8000, false) == "329-20-200");
    CHECK(dmrFleetText(0x100001 + 0x8000 + 101, true) == "329-21-901");
    CHECK(dmrFleetText(0x100001 + 69 * 100 + 99, true) == "328-89-999");
    CHECK(dmrFleetText(0x100001 + 70 * 100, true).empty());
    CHECK(dmrFleetText(2345678 - 1300000, false).empty());   // a flat ID (amateur networks): below the plan
    CHECK(dmrFleetText(0x100000, true).empty());
    printf(fails ? "DMR fleet number tests FAILED\n" : "DMR fleet number tests passed\n");
    return fails ? 1 : 0;
}
