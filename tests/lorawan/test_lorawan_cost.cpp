// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the LoRaWAN receiver (EU868 at 4 Msps: the LoRa channels in both directions and the FSK channel) costs on noise alone, against a chain
// of dependent products timed in the same program: the ratio says little about the machine and much about the code.
// On an Apple M-series processor: 0.17 of a core before 5.9 (about 37 products a sample), 0.065 now (about 12).
#include "dect2/dsp/gen_util.h"
#include "dect2/lorawan/lorawan_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <random>
#include <vector>
using namespace dect2;

static constexpr double kLeast = 0.5;   // seconds of processor time per measurement

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static double noiseNs(const std::vector<cf32>& x, uint32_t& demodulators, bool& fskOn) {   // for each sample
    LorawanReceiver rx;
    rx.configure(4e6);
    rx.setSignalOffset(-1e5);
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
        n += (double)x.size();
        t = processCpuSecs();
    }
    LorawanTelemetry tel;
    rx.telemetry(tel, 0);
    demodulators = tel.demodulators;
    fskOn = false;
    for (const auto& c : tel.channels) fskOn |= c.fsk && c.inBand;
    return (t - t0) / n * 1e9;
}

int main() {
    std::vector<cf32> x(4000000);
    std::mt19937 rng(5);
    genutil::PortableNormal noise(0.05f);
    noise.add(x.data(), x.size(), rng);
    double ratio = 1e9, ns = 0;
    uint32_t demodulators = 0;
    bool fskOn = false;
    for (int k = 0; k < 3; k++) {   // the least of three: another program can only add to the time
        const double chain = chainNs();
        ns = noiseNs(x, demodulators, fskOn);
        ratio = std::min(ratio, ns / chain);
    }
    printf("LoRaWAN on noise: %.1f ns a sample (%.3f of a core at 4 Msps), %.1f products\n", ns, ns * 4e-3, ratio);
    CHECK(demodulators > 40 && fskOn, "%u demodulators, FSK %d: not the whole plan", demodulators, (int)fskOn);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;   // other compilers and the portable FFT: 64 products on GitHub's ARM machines
#endif
    CHECK(ratio < 20 * room, "a sample of noise costs %.1f products", ratio);
    return testSummary("lorawan cost");
}
