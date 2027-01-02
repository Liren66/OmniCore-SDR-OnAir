// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The search for an ATSC 3.0 signal. What it costs while there is only noise, against a chain of dependent products timed in the same program: the
// ratio says little about the machine and much about the code. And that the cheap look in front of the full search lets signals through that are
// weak, or far from the middle of the band and hardly above the noise.
#include "dect2/atsc3/atsc3_frame.h"
#include "dect2/atsc3/atsc3_sync.h"
#include "dect2/dsp/gen_util.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::atsc3;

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

static void addNoise(std::vector<cf32>& x, double power, uint32_t seed) {
    std::mt19937 rng(seed);
    genutil::PortableNormal nz((float)std::sqrt(power / 2));
    nz.add(x.data(), x.size(), rng);
}

static void feed(Atsc3Sync& s, double rate, const std::vector<cf32>& x) {
    const size_t block = (size_t)(rate * 0.01);
    for (size_t i = 0; i < x.size(); i += block) s.push(&x[i], std::min(block, x.size() - i));
}

static double noiseNs(double rate) {   // for each sample
    std::vector<cf32> x((size_t)rate, cf32(0, 0));
    addNoise(x, 1.0, 3);
    const double t0 = processCpuSecs();
    double t = t0;
    int runs = 0;
    while (t - t0 < kLeast) {
        Atsc3Receiver rx;
        Atsc3Sync s(rate, &rx);
        feed(s, rate, x);
        CHECK(s.stats().searches > 20 && s.stats().bootstraps == 0, "%ld searches found %ld bootstraps in noise", (long)s.stats().searches, (long)s.stats().bootstraps);
        runs++;
        t = processCpuSecs();
    }
    return (t - t0) * 1e9 / ((double)x.size() * runs);
}

// one frame of a 6 MHz channel with its bootstrap, of power 1, at the radio's rate
static std::vector<cf32> frameAt(double rate) {
    FrameSetup fs;
    fs.bs.bsrCoefficient = 2; fs.bs.numSymbols = 4; fs.bs.preambleStructure = 10;
    fs.fftCode = 0; fs.guardCode = 5; fs.spPattern = 4; fs.l1DetailMode = 2; fs.numSymbols = 36; fs.sbsNullCells = 16;
    FramePlp p;
    p.id = 1; p.cod = 1;
    std::mt19937 rng(5);
    for (int i = 0; i < 12; i++) {
        std::vector<uint8_t> d((size_t)(Bicm(plpBicm(p)).kPayload() / 8));
        for (uint8_t& v : d) v = (uint8_t)rng();
        d[0] = 0;
        p.bbPackets.push_back(d);
    }
    const std::vector<cf32> f = buildFrame(fs, {p}), boot = generateBootstrap(fs.bs);
    double pw = 0;
    for (const cf32& v : f) pw += std::norm(v);
    const float g = (float)std::sqrt((double)f.size() / std::max(pw, 1e-9));
    std::vector<cf32> a, d;
    resampleExact(boot.data(), boot.size(), kBootstrapRate, rate, a);
    resampleExact(f.data(), f.size(), postBootstrapRate(fs.bs), rate, d);
    for (const cf32& v : d) a.push_back(v * g);
    return a;
}

// how many of `starts` receptions of 0.2 s find the bootstrap at the right carrier offset; snr in the 6.144 MHz of the bootstrap
static int found(double rate, double offsetHz, double snr, int starts) {
    const std::vector<cf32> frame = frameAt(rate);
    int good = 0;
    for (int k = 0; k < starts; k++) {
        std::vector<cf32> x((size_t)(0.24 * rate), cf32(0, 0));
        for (size_t i = (size_t)((0.02 + 0.002 * k) * rate), j = frame.size() * (size_t)k / (size_t)starts; i < x.size(); i++, j++) {
            const double a = std::fmod(2 * M_PI * offsetHz / rate * (double)i, 2 * M_PI);
            x[i] = frame[j % frame.size()] * cf32((float)std::cos(a), (float)std::sin(a));
        }
        addNoise(x, std::pow(10.0, -snr / 10) * rate / kBootstrapRate, 100u + (uint32_t)k);
        Atsc3Receiver rx;
        Atsc3Sync s(rate, &rx);
        feed(s, rate, x);
        if (s.stats().bootstraps > 0 && std::fabs(s.stats().cfoHz - offsetHz) < 200.0) good++;
    }
    return good;
}

int main() {
    const double chain = chainNs(), a = noiseNs(10e6) / chain, b = noiseNs(20e6) / chain;
    printf("  one product %.2f ns; a sample of noise costs %.1f products at 10 Msamples/s and %.1f at 20\n", chain, a, b);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(a < 5.0 * room, "a sample of noise at 10 Msamples/s costs %.1f products", a);
    CHECK(b < 3.5 * room, "a sample of noise at 20 Msamples/s costs %.1f products", b);

    const int weak = found(10e6, 0.0, -3.0, 8), aside = found(10e6, 400e3, 5.0, 8), edge = found(20e6, 5e6, 5.1, 12);
    printf("  of 8 starts the bootstrap was found in %d at -3 dB, %d at 5 dB and 400 kHz off, %d of 12 at 5.1 dB and 5 MHz off\n", weak, aside, edge);
    CHECK(weak >= 7, "%d of 8 at -3 dB", weak);
    CHECK(aside >= 7, "%d of 8 at 400 kHz", aside);
    CHECK(edge >= 7, "%d of 12 at 5 MHz", edge);
    return testSummary("atsc3 bootstrap gate");
}
