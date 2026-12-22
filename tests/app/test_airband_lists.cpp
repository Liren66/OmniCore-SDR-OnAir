// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Airband (#959): saved channel lists, save / rename / delete (app/airband/airband_lists.h).
#include "../../app/airband/airband_lists.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using namespace airlists;
    std::vector<List> v;
    CHECK(save(v, "Helicopters", "v3:a;") == 0 && save(v, "  SBRJ + extras ", "v3:b;") == 1, "two lists saved");
    CHECK(v[1].first == "SBRJ + extras", "the name is trimmed");
    CHECK(save(v, "Helicopters", "v3:c;") == 0 && v.size() == 2 && v[0].second == "v3:c;", "the same name replaces that list");
    CHECK(save(v, "   ", "v3:d;") == -1 && v.size() == 2, "an empty name saves nothing");

    CHECK(rename(v, 0, "Heli Rio") == RenameResult::Ok && v[0].first == "Heli Rio" && v[0].second == "v3:c;", "renamed, channels kept");
    CHECK(rename(v, 0, "SBRJ + extras") == RenameResult::Taken && v[0].first == "Heli Rio", "a name another list has is refused");
    CHECK(rename(v, 1, " SBRJ + extras") == RenameResult::Ok, "a list may keep its own name");
    CHECK(rename(v, 1, "") == RenameResult::Empty && v[1].first == "SBRJ + extras", "an empty name is refused");
    CHECK(rename(v, 5, "x") == RenameResult::NoList, "no such list");

    CHECK(remove(v, 0) && v.size() == 1 && v[0].first == "SBRJ + extras", "delete");
    CHECK(!remove(v, 3) && v.size() == 1, "delete of no list");
    CHECK(find(v, "SBRJ + extras") == 0 && find(v, "Heli Rio") < 0, "find");

    std::printf(failures ? "%d failures\n" : "airband_lists: all ok\n", failures);
    return failures ? 1 : 0;
}
