// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the 802.11p receiver costs on noise and with a little traffic, against a chain of dependent products timed in the same program: the ratio
// says little about the machine and much about the code. The channel filter must run only where a frame may be, and no frame may be missed for it.
#include "dect2/avroad/avroad_rx.h"
#include "dect2/avroad/avroad_tel.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/wifi/wifi_ofdm.h"
#include "dect2/wifi/wifi_proto.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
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

static uint64_t messages(const std::vector<cf32>& x, size_t block) {
    AvRoadReceiver rx;
    rx.setVariant(avroad::ItsG5);
    rx.configure(10e6);
    for (size_t i = 0; i < x.size(); i += block) rx.feed(&x[i], std::min(block, x.size() - i));
    const std::vector<cf32> tail(65536);
    for (int i = 0; i < 46; i++) rx.feed(tail.data(), tail.size());   // 0.3 s: the next report
    AvRoadTelemetry t;
    rx.telemetry(t, 0);
    return t.blocksOk;
}

static double sampleNs(const std::vector<cf32>& x) {
    AvRoadReceiver rx;
    rx.setVariant(avroad::ItsG5);
    rx.configure(10e6);
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
        n += (double)x.size();
        t = processCpuSecs();
    }
    return (t - t0) / n * 1e9;
}

int main() {
    std::mt19937 rng(11);
    genutil::PortableNormal noise(0.01f);
    std::vector<cf32> idle(4000000), busy;
    noise.add(idle.data(), idle.size(), rng);

    // a WAVE short message in a QoS data frame, 100 times, 12 dB above the noise; carrier offsets up to 20 ppm of 5.9 GHz, every start another one
    std::vector<uint8_t> mpdu(26, 0x11);
    mpdu[0] = 0x88; mpdu[1] = 0;
    for (int b : {0xAA, 0xAA, 0x03, 0, 0, 0, 0x88, 0xDC}) mpdu.push_back((uint8_t)b);
    mpdu.resize(mpdu.size() + 60, 0x5A);
    const uint32_t crc = wifi::crc32(mpdu.data(), mpdu.size());
    for (int i = 0; i < 4; i++) mpdu.push_back((uint8_t)(crc >> (8 * i)));
    constexpr int kFrames = 100;
    const float amp = 0.01f * std::sqrt(2.f) * std::pow(10.f, 12 / 20.f);
    for (int f = 0; f < kFrames; f++) {
        busy.resize(busy.size() + 20000 + rng() % 5000);
        const std::vector<cf32> p = wifi::ofdm::txPpdu(mpdu, 0x5D, f % 2 != 0);
        const double w = 2 * 3.14159265358979 * 118e3 / 10e6 * (f % 5 - 2) / 2;
        for (size_t i = 0; i < p.size(); i++) busy.push_back(p[i] * std::polar(amp, (float)std::fmod(w * (double)i, 6.28318530717959)));
    }
    busy.resize(busy.size() + 20000);
    noise.add(busy.data(), busy.size(), rng);

    for (size_t block : {(size_t)333, (size_t)16384, (size_t)100000}) {
        const uint64_t got = messages(busy, block);
        CHECK(got == kFrames, "blocks of %zu samples: %llu of %d messages", block, (unsigned long long)got, kFrames);
    }
    CHECK(messages(idle, 16384) == 0, "messages out of noise");

    const double chain = chainNs(), quiet = sampleNs(idle) / chain, traffic = sampleNs(busy) / chain;
    printf("  one product %.2f ns; a sample costs %.2f products on noise, %.2f with traffic\n", chain, quiet, traffic);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 3;
#endif
    CHECK(quiet < 2 * room, "a sample of noise costs %.2f products", quiet);
    CHECK(traffic < 4.5 * room, "a sample with traffic costs %.2f products", traffic);
    return testSummary("its cost");
}
