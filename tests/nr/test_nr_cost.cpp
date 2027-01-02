// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the 5G NR cells receiver costs on noise at 20 Msps with seven raster points in the band: the search of a block, and the whole receiver
// once its first blocks are done, against a chain of dependent products timed in the same program.
#include "dect2/common/stable_random.h"
#include "dect2/nr/nr_phy.h"
#include "dect2/nr/nr_rx.h"
#include "dect2/nr/nr_tel.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <chrono>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

int main() {
    const double fs = 20e6, chain = chainNs();
    std::vector<cf32> x((size_t)(fs * 0.4));
    std::mt19937 rng(11);
    dect2::normal_distribution<float> g(0.f, 0.1f);
    for (cf32& v : x) v = cf32(g(rng), g(rng));
    NrReceiver rx;
    rx.configure(fs);
    rx.setCenterHz(3541.44e6);
    size_t at = 0;
    double cpu = 0, samples = 0;
    NrTelemetry t;
    uint64_t blocks0 = 0;
    // the search keeps up with the samples here (feed waits for it), so the count of blocks does not depend on the machine
    for (double sec = 0; sec < 2.4; sec += 65536 / fs) {
        const bool count = sec >= 0.5;   // after the blocks that follow each other at once
        if (count && !samples) { rx.telemetry(t, 0); blocks0 = t.blocks; }
        const double c0 = processCpuSecs();
        rx.feed(&x[at], 65536);
        while (rx.busy()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if (count) { cpu += processCpuSecs() - c0; samples += 65536; }
        at = at + 2 * 65536 <= x.size() ? at + 65536 : 0;
    }
    rx.telemetry(t, 0);
    const double cost = cpu * 1e9 / samples / chain;
    printf("  one product %.2f ns; a sample of noise costs %.1f products (%d raster points, %d blocks)\n", chain, cost, t.lastCandidates, (int)(t.blocks - blocks0));
    CHECK(t.lastCandidates == 7 && t.blocks - blocks0 >= 3 && t.cells.empty(), "%d raster points, %d blocks, %zu cells", t.lastCandidates, (int)(t.blocks - blocks0), t.cells.size());
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(cost < 28 * room, "a sample of noise costs %.1f products", cost);
    return testSummary("nr cost");
}
