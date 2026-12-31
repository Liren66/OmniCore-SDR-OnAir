// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the LDPC stage of ATSC 3.0 costs with a good signal (64800 bits, 256QAM 9/15, about 5 dB above threshold), against a chain of dependent
// products timed in the same program. The 8-bit decoder runs first: with the float decoder alone a block costs about three times as much.
#include "dect2/atsc3/atsc3_bicm.h"
#include "dect2/common/stable_random.h"
#include "dect2/common/stage_prof.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::atsc3;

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

static double ldpcSeconds() {
    for (auto& e : prof::stageProfSnapshot())
        if (e.first == "a3.ldpc") return e.second.first;
    return 0;
}

int main() {
    // the CPU decoder is what is timed here
#ifdef _WIN32
    _putenv_s("DECT2_NOGPU", "1");
#else
    setenv("DECT2_NOGPU", "1", 1);
#endif
    BicmConfig c;
    c.nInner = 64800; c.rate15 = 9; c.bitsPerCell = 8;
    const Bicm bicm(c);
    CHECK(bicm.ok(), "256QAM 9/15 exists");
    constexpr int blocks = 16;
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, (float)std::sqrt(std::pow(10.0, -21.0 / 10) / 2));
    std::vector<std::vector<uint8_t>> sent((size_t)blocks);
    std::vector<std::vector<cf32>> cells((size_t)blocks);
    std::vector<const cf32*> ptr;
    for (int b = 0; b < blocks; b++) {
        sent[(size_t)b].resize((size_t)bicm.kPayload());
        for (auto& v : sent[(size_t)b]) v = (uint8_t)(rng() & 1);
        cells[(size_t)b] = bicm.encode(sent[(size_t)b]);
        for (cf32& v : cells[(size_t)b]) { const float re = g(rng); v += cf32(re, g(rng)); }
        ptr.push_back(cells[(size_t)b].data());
    }
    const double chain = chainNs();
    prof::stageProfEnable(true);
    double best = 1e30;
    for (int run = 0; run < 5; run++) {
        std::vector<std::vector<uint8_t>> got;
        std::vector<char> ok;
        const double t0 = ldpcSeconds();
        bicm.decodeBatch(ptr, (float)std::pow(10.0, -21.0 / 10), got, ok);
        best = std::min(best, (ldpcSeconds() - t0) * 1e9 / blocks);
        for (int b = 0; b < blocks; b++) CHECK(ok[(size_t)b] && got[(size_t)b] == sent[(size_t)b], "block %d is not decoded", b);
    }
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;   // as the other cost tests
#endif
    printf("  one product %.2f ns; a block's LDPC costs %.0f products\n", chain, best / chain);
    CHECK(best / chain < 500e3 * room, "a block's LDPC costs %.0f products", best / chain);
    return testSummary("atsc3 ldpc cost");
}
