// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the HFDL receiver costs at 2 Msps with the station table's channels, on noise alone and with bursts on three channels: all threads together,
// against a chain of dependent products timed in the same program. The ratio says little about the machine and much about the code.
#include "dect2/common/stable_random.h"
#include "dect2/hfdl/hfdl_gen.h"
#include "dect2/hfdl/hfdl_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <cmath>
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
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

struct Result { double ns = 0; int channels = 0; unsigned long long good = 0; };

static Result receive(int busy) {
    const double rate = 2e6, centre = 8.9e6, secs = 8;
    const size_t block = 40000;
    const double dials[3] = {8.912e6, 8.927e6, 8.942e6};
    HfdlReceiver rx;
    rx.configure(rate);
    rx.setCenterHz(centre);
    std::vector<HfdlWave> bursts;
    for (int b = 0; b < busy; b++)
        for (int k = 0; k < 2; k++) {
            HfdlWave w = hfdlMakeWave(1, hfdlMpduDown(1, 23, {hfdlUnnumbered(hfdlAcarsHfnpdu("N1UA", "H1", '2', "COST", true))}), {}, (uint32_t)(1 + b + 3 * k));
            w.start = (0.3 + 0.3 * b + 3.5 * k) * rate;
            w.carHz = dials[b] + kHfdlCarrierHz - centre + 15 * b;
            w.amp = 0.1;
            bursts.push_back(std::move(w));
        }
    const float sigma = (float)std::sqrt(0.01 / 100 * (rate / kHfdlBaud) / 2);   // 20 dB
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, sigma);
    std::vector<cf32> x(block);
    double cpu = 0;
    size_t samples = 0;
    for (int64_t pos = 0; pos < (int64_t)(secs * rate); pos += (int64_t)block) {
        for (cf32& v : x) { const float re = g(rng); v = cf32(re, g(rng)); }
        for (const HfdlWave& w : bursts)
            if (w.start < (double)(pos + (int64_t)block) + rate && w.endSample(rate) > (double)pos - rate) hfdlRender(w, x.data(), pos, block, rate);
        const double t0 = processCpuSecs();
        rx.feed(x.data(), block);
        cpu += processCpuSecs() - t0;
        samples += block;
    }
    HfdlTelemetry t;
    rx.telemetry(t, ~0ull);
    Result r;
    for (const auto& c : t.channels) r.channels += c.inBand ? 1 : 0;
    r.good = t.blocksOk;
    r.ns = cpu * 1e9 / (double)samples;
    return r;
}

int main() {
    const double chain = chainNs();
    const Result idle = receive(0), busy = receive(3);
    printf("  one product %.2f ns; a sample of %d channels costs %.1f products on noise, %.1f with bursts on three of them (%llu decoded)\n", chain, idle.channels, idle.ns / chain,
           busy.ns / chain, busy.good);
    CHECK(idle.channels >= 10, "%d channels in band", idle.channels);
    CHECK(idle.good == 0, "%llu bursts out of noise", idle.good);
    CHECK(busy.good == 6, "%llu of 6 bursts", busy.good);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    // measured on a Mac: 10 and 10; 54 and 47 with a correlation for every trial offset, a mixer for every channel at the full sub-band rate and the workers woken for each block
    CHECK(idle.ns / chain < 18 * room, "a sample of noise costs %.1f products", idle.ns / chain);
    CHECK(busy.ns / chain < 18 * room, "a sample with bursts costs %.1f products", busy.ns / chain);
    return testSummary("hfdl_cost");
}
