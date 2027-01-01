// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A sample that is no number (NaN, infinite) costs the DVB-T2 receiver at most the frames around it (the engine drops those of a radio before it).
// The estimate of the DC offset takes every sample in and lives through a reset: one such sample used to end DVB-T2 until the program was restarted.
#include "dect2/t2/t2gen.h"
#include "dect2/t2/t2rx.h"
#include <algorithm>
#include <cstdio>
#include <limits>
#include <vector>
using namespace dect2;
static int fails = 0;

static void feedAll(T2Receiver& rx, const std::vector<std::vector<cf32>>& frames) {
    for (const auto& x : frames)
        for (size_t o = 0; o < x.size(); o += 65536) rx.feed(x.data() + o, std::min<size_t>(65536, x.size() - o));
}

int main() {
    TxParams tp;
    tp.s2field1 = 4; tp.ext = true; tp.giIdx = 3; tp.dataSymbols = 0;
    T2Generator gen(tp);
    std::vector<std::vector<cf32>> frames(12);
    for (auto& f : frames) gen.nextFrame(f);
    const double fn = 64e6 / 7;
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    const struct { const char* name; cf32 bad; bool reset, none; } cases[] = {
        {"no bad sample", {}, true, true}, {"NaN, then a reset", {nan, 0.1f}, true, false}, {"infinite, then a reset", {0.1f, inf}, true, false}, {"NaN, no reset", {0.1f, nan}, false, false}};
    for (const auto& c : cases) {
        T2Receiver rx;
        rx.configure(fn, 8);
        std::vector<cf32> first(65536, cf32(0.01f, 0.01f));
        if (!c.none) first[30000] = c.bad;
        rx.feed(first.data(), first.size());
        if (c.reset) rx.reset();
        feedAll(rx, frames);
        RxTelemetry t;
        rx.telemetry(t, 0);
        printf("%-24s P1 %llu, L1-pre %d, L1-post %d\n", c.name, (unsigned long long)t.p1Count, t.l1preOk, t.l1postOk);
        if (!t.l1preOk || !t.l1postOk) { printf("FAIL: %s: the signal after it is not decoded\n", c.name); fails++; }
    }
    printf(fails ? "t2 bad samples FAILED\n" : "t2 bad samples passed\n");
    return fails ? 1 : 0;
}
