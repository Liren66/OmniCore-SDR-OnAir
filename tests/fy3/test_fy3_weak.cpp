// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 AHRPT where about half of the frames still come through: here a clock that is a little unsteady, or soft values that are a little coarse,
// show at once. The noise is always the same, so the count only moves with the receiver.
#include "dect2/fy3/fy3_gen.h"
#include "dect2/fy3/fy3_rx.h"
#include "../common/test_util.h"
#include <cstdio>
#include <vector>
using namespace dect2;

int main() {
    unsigned long long good = 0, bad = 0;   // 1929 good; 1867 with 5-bit values at the scale of MPT and no clock error across the edges of the blocks
    for (uint32_t seed : {1u, 3u, 4u, 10u}) {
        Fy3GenConfig g;
        g.rate = 6e6; g.snrDb = 4.5; g.seed = seed;
        Fy3Generator gen(g);
        Fy3Receiver rx(0);
        rx.configure(g.rate);
        std::vector<cf32> x(65536);
        for (double n = 0; n < 2 * g.rate; n += (double)x.size()) { gen.generate(x.data(), x.size()); rx.feed(x.data(), x.size()); }
        Fy3Telemetry t;
        rx.telemetry(t, 0);
        printf("  seed %u: %llu good, %llu bad\n", seed, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        good += t.blocksOk; bad += t.blocksBad;
    }
    CHECK(good >= 1900, "%llu good frames, %llu bad", good, bad);
    return testSummary("fy3 weak");
}
