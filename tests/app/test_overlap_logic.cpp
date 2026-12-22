// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The --shot overlap check (app/ui/overlap_logic.h): text over text is found, text beside text or a line below is not, a shadow copy is
// not, and text in different windows is not compared.
#include "../../app/ui/overlap_logic.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

static overlap::Run run(int g, float x0, float y0, float x1, float y1, const char* t) { overlap::Run r; r.group = g; r.x0 = x0; r.y0 = y0; r.x1 = x1; r.y1 = y1; r.text = t; return r; }

int main() {
    using overlap::meets;
    CHECK(meets(run(0, 0, 0, 100, 13, "Frequency"), run(0, 60, 2, 140, 15, "Gain")), "two labels on top of each other");
    CHECK(!meets(run(0, 0, 0, 100, 13, "Frequency"), run(0, 101, 0, 140, 13, "Gain")), "side by side");
    CHECK(!meets(run(0, 0, 0, 100, 13, "Frequency"), run(0, 99, 0, 140, 13, "Gain")), "1 px of kerning is not an overlap");
    CHECK(!meets(run(0, 0, 0, 100, 13, "line one"), run(0, 0, 12, 100, 25, "line two")), "a descender touching the next line");
    CHECK(meets(run(0, 0, 0, 100, 13, "line one"), run(0, 0, 8, 100, 21, "line two")), "lines drawn half over each other");
    CHECK(!meets(run(0, 10, 10, 60, 23, "Iridium"), run(0, 11, 11, 61, 24, "Iridium")), "a shadow copy of the same text");
    CHECK(meets(run(0, 10, 10, 60, 23, "Iridium"), run(0, 11, 11, 61, 24, "Inmarsat")), "other text at the same place");
    CHECK(!meets(run(0, 0, 0, 100, 13, "A"), run(1, 0, 0, 100, 13, "B")), "different windows are not compared");
    std::vector<overlap::Run> v = {run(0, 0, 0, 50, 13, "a"), run(0, 0, 40, 50, 53, "b"), run(0, 20, 5, 70, 18, "c"), run(1, 0, 0, 50, 13, "d"), run(0, 0, 100, 50, 113, "e")};
    const std::vector<overlap::Hit> h = overlap::find(v);
    CHECK(h.size() == 1, "one pair in the list: %zu", h.size());
    CHECK(h.size() == 1 && ((h[0].a == 0 && h[0].b == 2) || (h[0].a == 2 && h[0].b == 0)), "the pair is a and c");
    CHECK(h.size() == 1 && h[0].w == 30.f && h[0].h == 8.f, "its overlap is 30 x 8 px");
    std::vector<overlap::Run> many;
    for (int i = 0; i < 50; i++) many.push_back(run(0, 0, 0, 10, 10, i % 2 ? "x" : "y"));
    CHECK(overlap::find(many, 7).size() == 7, "the list stops at the limit");
    std::printf(failures ? "overlap logic: %d failure(s)\n" : "overlap logic: ok\n", failures);
    return failures ? 1 : 0;
}
