// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The search for a carrier of any symbol rate on noise that is not perfectly even. Stretches of rippled noise passed for weak carriers, and hunting one
// takes ten times what the search does: on noise with ripple and without, no carrier may be reported and the receiver must stay cheap (measured against
// a chain of products that each wait for the one before, timed in the same program). And what makes the search stricter must not lose carriers: a weak
// one 5 Msym/s wide is received, on both kinds of noise, and one whose spectrum an echo ripples is still found.
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include "../../core/src/dvbs/dvbs_spec.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/dvbs/dvbs_testkit.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::dvbs;

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
constexpr bool kTimed = false;   // the checks of a sanitizer cost far more than the receiver
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
constexpr bool kTimed = false;
#else
constexpr bool kTimed = true;
#endif
#else
constexpr bool kTimed = true;
#endif

#ifdef __APPLE__
constexpr double kRoom = 1;
#else
constexpr double kRoom = 3;      // other processors and compilers need more of the same chain
#endif
constexpr double kMost = 60;     // million products for a second of noise
constexpr double kFs = 10e6;
constexpr size_t kBlock = 65536;

static double product() {        // seconds for one
    volatile float seed = 1.0000001f;
    const float m = seed;
    float v = 1;
    double n = 0, t = 0;
    const double t0 = threadCpuSecs();
    while (t < 0.2) {
        for (int k = 0; k < 1000000; k++) v = v * m + 1e-9f;
        if (v > 1e6f) v = 1;
        n += 1e6;
        t = threadCpuSecs() - t0;
    }
    seed = v;
    return t / n;
}

// Noise only: `seed` picks where NoiseSource begins (its table repeats, so its spectrum has ripple), 0 = fresh values all the way
static void noise(uint32_t seed) {
    const std::string what = seed ? "rippled noise " + std::to_string(seed) : "even noise";
    genutil::NoiseSource table(seed);
    genutil::PortableNormal fresh(0.1f);
    std::mt19937 rng(11);
    DvbsReceiver rx;
    rx.setBlocking(true); rx.setComputeMode(0); rx.configure(kFs);
    int hunts = 0;
    rx.setLogCallback([&](const std::string& s) { if (s.find("carrier found") != std::string::npos) { hunts++; printf("%s: %s\n", what.c_str(), s.c_str()); } });
    const double one = product();
    std::vector<cf32> x(kBlock);
    double t = 0, secs = 0;
    while (secs < 5) {
        std::fill(x.begin(), x.end(), cf32());
        if (seed) table.add(x.data(), kBlock, 0.1f);
        else fresh.add(x.data(), kBlock, rng);
        const double t0 = processCpuSecs();
        rx.feed(x.data(), kBlock);
        rx.flush();
        t += processCpuSecs() - t0;
        secs += kBlock / kFs;
    }
    const double cost = t / secs / one * 1e-6;
    printf("%s: %d hunts, %.1f million products a second (limit %.0f), %.2f s of processor time\n", what.c_str(), hunts, cost, kMost * kRoom, t);
    CHECK(hunts == 0, "%s: %d carriers reported", what.c_str(), hunts);
    CHECK(!kTimed || cost < kMost * kRoom, "%s: %.1f million products a second", what.c_str(), cost);
}

// DVB-S2 QPSK 1/4 at 5 Msym/s, half a dB over its threshold: 1.7 dB under the noise
static void weakCarrier(bool rippled) {
    DvbsSignalConfig s;
    s.tx.standard = 2; s.tx.mod = kQpsk; s.tx.rate = 0; s.tx.pilots = false; s.tx.rollOff = 0.25; s.tx.symbolRate = 5e6;
    s.sampleRate = kFs; s.snrDb = 200; s.level = 0.05; s.cfoHz = 120e3; s.clockPpm = 5;
    uint64_t sent = 0;
    s.ts = [&](uint8_t* p) { testPacket(sent++, p); };
    DvbsSignal sig(s);
    const float sigma = (float)(s.level * std::sqrt(kFs / s.tx.symbolRate / std::pow(10.0, (s2QefEsN0(kQpsk, 0, false) + 0.5) / 10) / 2));
    genutil::NoiseSource table(5);
    genutil::PortableNormal fresh(sigma);
    std::mt19937 rng(3);
    uint64_t good = 0, bad = 0;
    DvbsReceiver rx;
    rx.setBlocking(true); rx.setComputeMode(0); rx.configure(kFs);
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        for (size_t i = 0; i < n; i++, p += 188) {
            uint8_t want[188];
            testPacket(((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7], want);
            (std::memcmp(p, want, 188) == 0 ? good : bad)++;
        }
    });
    std::vector<cf32> x(kBlock);
    double secs = 0;
    for (; secs < 3 && good < 200; secs += kBlock / kFs) {
        sig.generate(x.data(), kBlock);
        if (rippled) table.add(x.data(), kBlock, sigma);
        else fresh.add(x.data(), kBlock, rng);
        rx.feed(x.data(), kBlock);
        rx.flush();
    }
    printf("weak carrier on %s noise: %llu packets, %llu wrong, after %.2f s\n", rippled ? "rippled" : "even", (unsigned long long)good, (unsigned long long)bad, secs);
    CHECK(good >= 200 && bad == 0, "weak carrier, %s noise: %llu packets, %llu wrong", rippled ? "rippled" : "even", (unsigned long long)good, (unsigned long long)bad);
}

// Averaged spectra of a carrier of 7 Msym/s, 7 dB under the noise, with an echo 3 dB weaker and 3 us later: its ripple is the carrier's, not the noise's
static void echo() {
    constexpr int kBins = 32768, kSegments = 24, kLooks = 40;
    constexpr double kRate = 7e6, kExcess = 0.2;
    std::mt19937 rng(1);
    genutil::PortableNormal nd;
    int found = 0;
    for (int look = 0; look < kLooks; look++) {
        std::vector<double> p(kBins);
        for (int k = 0; k < kBins; k++) {
            const double f = (k - kBins / 2) * kFs / kBins, x = std::fabs(f) / kRate, turn = 2 * 3.14159265358979;
            const double shape = x < 0.375 ? 1 : x > 0.625 ? 0 : std::pow(std::cos(turn * (x - 0.375)), 2);
            const double through = std::norm(1.0 + std::polar(0.7079, turn * (f * 3e-6 + (double)look / kLooks))) / 1.5;
            double sum = 0;
            for (int i = 0; i < 2 * kSegments; i++) { const double v = nd(rng); sum += v * v; }
            p[(size_t)k] = (1 + kExcess * through * shape) * sum / (2 * kSegments);
        }
        const std::vector<SpectrumResult> all = analyseAllPsd(p, kFs, kSegments);
        found += std::any_of(all.begin(), all.end(), [&](const SpectrumResult& r) { return r.zscore >= 8.f && std::fabs(r.centerHz) < 0.1 * kRate && std::fabs(r.rateHz / kRate - 1) < 0.1; });
    }
    printf("weak carrier with an echo: found in %d of %d spectra\n", found, kLooks);
    CHECK(found > kLooks / 2, "weak carrier with an echo: found in %d of %d spectra", found, kLooks);
}

int main() {
    noise(5);
    noise(11);
    noise(0);
    weakCarrier(false);
    weakCarrier(true);
    echo();
    return testSummary("dvbs_floor");
}
