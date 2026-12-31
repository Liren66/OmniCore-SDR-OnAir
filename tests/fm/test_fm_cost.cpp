// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the FM broadcast receiver costs at 1.25 Msps with a stereo station that carries RDS, and on noise alone, where it once cost more than with a
// station: against a chain of dependent products timed in the same program. The ratio says little about the machine and much about the code.
#include "dect2/common/stable_random.h"
#include "dect2/fm/fm_gen.h"
#include "dect2/fm/fm_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <random>
#include <vector>
using namespace dect2;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < 0.3) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

struct Result { double ns = 0; FmTelemetry tel; };

// 1.5 s to lock, or to find that nothing is there, then the best of three times 2 s; the generator's own time stays out
static Result receive(bool station) {
    constexpr double kRate = 1.25e6;
    constexpr size_t kBlock = 25000;
    FmGenConfig g;
    g.rate = kRate; g.cnrDb = 45; g.stereo = g.rds = true; g.leftAmp = g.rightAmp = 0.4f;
    FmGenerator gen(g);
    std::mt19937 rng(7);
    dect2::normal_distribution<float> gauss(0.f, 0.05f);
    FmReceiver rx;
    rx.setSilent(true);
    rx.configure(kRate);
    rx.setStationFinder(false);
    std::vector<cf32> x(kBlock);
    Result r;
    r.ns = 1e9;
    double cpu = 0;
    for (int k = 0; k < 375; k++) {
        if (station) gen.generate(x.data(), kBlock, 0.3f);
        else for (cf32& v : x) { const float re = gauss(rng); v = cf32(re, gauss(rng)); }
        if (k >= 75 && (k - 75) % 100 == 0) cpu = 0;
        const double t0 = processCpuSecs();
        rx.feed(x.data(), kBlock);
        cpu += processCpuSecs() - t0;
        if (k >= 75 && (k - 75) % 100 == 99) r.ns = std::min(r.ns, cpu * 1e9 / (100.0 * kBlock));
    }
    rx.telemetry(r.tel, 0);
    return r;
}

int main() {
    const double chain = chainNs();
    const Result station = receive(true), noise = receive(false);
    printf("  one product %.2f ns; a sample costs %.1f products with a station (%llu RDS groups), %.1f on noise\n", chain, station.ns / chain,
           (unsigned long long)station.tel.rdsGroups, noise.ns / chain);
    CHECK(station.tel.carrier && station.tel.stereo && station.tel.rdsGroups > 50, "the station: carrier %d, stereo %d, %llu groups", station.tel.carrier,
          station.tel.stereo, (unsigned long long)station.tel.rdsGroups);
    CHECK(!noise.tel.carrier && noise.tel.rdsGroups == 0, "noise: carrier %d, %llu groups", noise.tel.carrier, (unsigned long long)noise.tel.rdsGroups);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    // measured on a Mac: 19 and 19 (22 and 22 with the portable code), where noise once took 32 and 39
    CHECK(station.ns / chain < 32 * room, "a sample with a station costs %.1f products", station.ns / chain);
    CHECK(noise.ns / chain < 27 * room, "a sample of noise costs %.1f products", noise.ns / chain);
    return testSummary("fm cost");
}
