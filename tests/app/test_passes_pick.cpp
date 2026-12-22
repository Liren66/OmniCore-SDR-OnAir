// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window (#983): only the ticked satellites, more than one followed satellite, IQ recording of armed passes (app/panels/passes_pick_logic.h).
#include "../../app/panels/passes_pick_logic.h"
#include <cstdio>
#include <string>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using namespace passpick;
    const std::vector<int> ticked = {25544, 57166};
    CHECK(listedSat(true, ticked, 25544) && listedSat(true, ticked, 57166), "a ticked satellite is listed");
    CHECK(!listedSat(true, ticked, 33591), "an unticked satellite is not listed (and so not taken by itself)");
    CHECK(listedSat(false, ticked, 33591), "with the switch off every satellite is listed");
    CHECK(listedSat(true, {}, 33591), "nothing ticked: every satellite is listed, not none");

    std::vector<int> f;
    CHECK(toggle(f, 25544) && toggle(f, 57166) && f.size() == 2, "two satellites followed at once");
    CHECK(contains(f, 25544) && contains(f, 57166) && !contains(f, 1), "both are followed");
    CHECK(!toggle(f, 25544) && f.size() == 1 && f[0] == 57166, "a second click stops following only that one");
    CHECK(!toggle(f, 0) && f.size() == 1, "no satellite chosen: nothing changes");

    CHECK(encode({25544, 57166}) == "25544,57166", "settings text");
    const std::vector<int> d = decode("25544,x,57166,,25544,-3,57166 ");
    CHECK(d.size() == 2 && d[0] == 25544 && d[1] == 57166, "bad entries and repeats are dropped (got %zu)", d.size());
    CHECK(decode(encode({40069, 28654})) == std::vector<int>({40069, 28654}), "round trip");

    CHECK(!recordIq(false, true, false), "an armed pass with 'save the IQ recording' off writes no IQ file");
    CHECK(recordIq(false, false, true), "an armed pass records by default");
    CHECK(recordIq(true, true, false) && !recordIq(true, false, true), "a followed pass keeps its own switch");

    const auto nameOf = [](int n) { return n == 25544 ? std::string("ISS") : n == 57166 ? std::string("METEOR-M2 3") : std::string(); };
    CHECK(names({25544, 57166}, nameOf) == "ISS, METEOR-M2 3", "followed satellites by name, not by number");
    CHECK(names({99999}, nameOf) == "#99999", "an unknown satellite shows its number");

    std::printf(failures ? "%d failures\n" : "passes_pick: all ok\n", failures);
    return failures ? 1 : 0;
}
