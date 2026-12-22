// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The map must stay inside its panel on a narrow phone screen (#991): app/adsb/map_fit.h.
#include "../../app/adsb/map_fit.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using namespace mapfit;
    CHECK(width(600, 1000) == 600, "a map that fits keeps its width");
    CHECK(width(520, 400) == 400, "portrait phone: 200*scale 2.6 asked, 400 left, the map takes 400");
    CHECK(width(1000, 1000) == 1000, "exactly the room");
    CHECK(width(300, 0) == 300, "no measured room (auto-sized window): the asked width");
    CHECK(width(3, 500) == 8, "never a sliver of nothing");
    CHECK(!roomForPanel(400, 190 * 2.6f, 8 * 2.6f, 120 * 2.6f), "the layer panel is left out of a narrow phone map");
    CHECK(roomForPanel(1200, 190 * 2.6f, 8 * 2.6f, 120 * 2.6f), "and kept on a wide one");
    std::printf(failures ? "%d failures\n" : "map_fit: all ok\n", failures);
    return failures ? 1 : 0;
}
