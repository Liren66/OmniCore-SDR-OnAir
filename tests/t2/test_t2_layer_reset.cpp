// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receiver follows the first T2 layer it meets (T2-Base or T2-Lite). That choice belongs to the channel: after a reset the next channel's
// layer counts. It used to stay, so one preamble of T2-Lite, or a false one that reads like it, hid every T2-Base channel until a restart.
#include "dect2/t2/t2gen.h"
#include "dect2/t2/t2rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;

static void feedAll(T2Receiver& rx, const std::vector<std::vector<cf32>>& frames, size_t from = 0, size_t to = 1000) {
    for (size_t f = from; f < std::min(to, frames.size()); f++)
        for (size_t o = 0; o < frames[f].size(); o += 65536) rx.feed(frames[f].data() + o, std::min<size_t>(65536, frames[f].size() - o));
}
static std::vector<std::vector<cf32>> signal(int s1) {
    TxParams tp;
    tp.s1 = s1; tp.s2field1 = s1 == 3 ? 1 : 4; tp.ext = s1 != 3; tp.giIdx = 3; tp.dataSymbols = 0;
    T2Generator gen(tp);
    std::vector<std::vector<cf32>> f(12);
    for (auto& x : f) gen.nextFrame(x);
    return f;
}
static void check(const char* name, T2Receiver& rx) {
    RxTelemetry t;
    rx.telemetry(t, 0);
    printf("%-44s P1 %llu, S1 %d, layer %d, L1-pre %d, L1-post %d\n", name, (unsigned long long)t.p1Count, t.p1.s1, t.t2Layer, t.l1preOk, t.l1postOk);
    if (!t.l1preOk || !t.l1postOk || t.p1.s1 != 0) { printf("FAIL: %s: the T2-Base signal is not decoded\n", name); fails++; }
}

int main() {
    const auto base = signal(0), lite = signal(3);
    {
        T2Receiver rx; rx.configure(64e6 / 7, 8);
        feedAll(rx, base);
        check("T2-Base alone", rx);
    }
    {
        T2Receiver rx; rx.configure(64e6 / 7, 8);
        feedAll(rx, lite);
        RxTelemetry t; rx.telemetry(t, 0);
        printf("%-44s P1 %llu, S1 %d, layer %d\n", "T2-Lite", (unsigned long long)t.p1Count, t.p1.s1, t.t2Layer);
        if (t.p1Count < 3 || t.p1.s1 != 3 || t.t2Layer != 2) { printf("FAIL: the T2-Lite signal is not found\n"); fails++; }
        rx.reset();
        feedAll(rx, base);
        check("T2-Base after T2-Lite and a reset", rx);
    }
    {   // one preamble of the other layer, its own L1 never decoded, and no reset: a false one must not decide the channel
        T2Receiver rx; rx.configure(64e6 / 7, 8);
        std::vector<cf32> one(lite[0].begin(), lite[0].begin() + 2048);
        one.resize(65536);
        rx.feed(one.data(), one.size());
        feedAll(rx, base);
        check("T2-Base after one preamble of T2-Lite", rx);
    }
    printf(fails ? "t2 layer reset FAILED\n" : "t2 layer reset passed\n");
    return fails ? 1 : 0;
}
