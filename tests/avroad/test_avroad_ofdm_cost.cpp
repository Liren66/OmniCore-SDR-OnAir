// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the C-V2X structure detector costs on noise, against a chain of dependent products timed in the same program (the ratio says little about
// the machine and much about the code), and that a weak signal after a long time of noise is found in the same windows whatever the block size is.
#include "../common/cpu_time.h"
#include "dect2/avroad/avroad_rx.h"
#include "dect2/avroad/avroad_tel.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;

static constexpr double kFs = 15360000;
static int fails = 0;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static void feed(AvRoadReceiver& r, const std::vector<cf32>& x, size_t block) {
    for (size_t i = 0; i < x.size(); i += block) r.feed(&x[i], std::min(block, x.size() - i));
}

static void testCost() {
    std::vector<cf32> x((size_t)(kFs * 0.2));
    std::mt19937 rng(5);
    genutil::PortableNormal noise(0.1f);
    noise.add(x.data(), x.size(), rng);
    AvRoadReceiver r;
    r.setVariant(avroad::Cv2x); r.configure(kFs);
    double best = 1e9;
    const double chain = chainNs();
    for (int k = 0; k < 4; k++) {
        double n = 0;
        const double t0 = threadCpuSecs();
        double t = t0;
        while (t - t0 < 0.4) { feed(r, x, 65536); n += (double)x.size(); t = threadCpuSecs(); }
        best = std::min(best, (t - t0) / n * 1e9);
    }
    double most = 5.0;      // 2.4 measured on an M2; 8.9 with one sample at a time
#ifndef __APPLE__
    most *= 3;
#endif
    printf("noise: %.2f ns a sample, %.2f products of the chain (at most %.1f)\n", best, best / chain, most);
    if (best / chain > most) { printf("FAIL: cost on noise\n"); fails++; }
}

static void testWeakAfterNoise() {
    std::mt19937 rng(9);
    genutil::PortableNormal noise(0.70710678f), part(0.42f);     // the signal 4.5 dB below the noise
    std::vector<cf32> x((size_t)(kFs * 0.2));
    std::vector<cf32> s(1024);
    for (size_t p = 777; p + 1096 <= x.size(); p += 1096) {
        std::fill(s.begin(), s.end(), cf32(0, 0));
        part.add(s.data(), s.size(), rng);
        for (size_t i = 0; i < 1096; i++) x[p + i] = s[(i + 1024 - 72) % 1024];
    }
    noise.add(x.data(), x.size(), rng);
    std::vector<cf32> quiet(1 << 16);
    std::vector<uint64_t> found;
    const size_t blocks[4] = {1, 1009, 65536, x.size()};
    AvRoadReceiver r[4];
    for (auto& q : r) { q.setVariant(avroad::Cv2x); q.configure(kFs); }
    for (size_t n = 0; n < (size_t)(kFs * 4); n += quiet.size()) {
        std::fill(quiet.begin(), quiet.end(), cf32(0, 0));
        noise.add(quiet.data(), quiet.size(), rng);
        for (auto& q : r) q.feed(quiet.data(), quiet.size());
    }
    for (int k = 0; k < 4; k++) {
        AvRoadTelemetry t;
        r[k].telemetry(t, 0);
        if (t.blocksOk) { printf("FAIL: structure found in noise\n"); fails++; }
        feed(r[k], x, blocks[k]);
        feed(r[k], std::vector<cf32>((size_t)(kFs * 0.3)), 65536);
        r[k].telemetry(t, 0);
        found.push_back(t.blocksOk);
        printf("weak signal after 4 s of noise, blocks of %zu: %llu windows\n", blocks[k], (unsigned long long)t.blocksOk);
        if (t.blocksOk < 3 || t.blocksOk != found[0]) { printf("FAIL: windows with the structure\n"); fails++; }
    }
}

int main() {
    testCost();
    testWeakAfterNoise();
    printf(fails ? "FAILED %d\n" : "all ok\n", fails);
    return fails != 0;
}
