// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the DVB-C2 receiver costs on a data slice over the whole channel, in 256-QAM, 1024-QAM and 4096-QAM with a good signal: all threads
// together, against a chain of dependent products timed in the same program. The ratio says little about the machine and much about the code.
#include "dect2/dvbc2/dvbc2_gen.h"
#include "dect2/dvbc2/dvbc2_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cstring>
#include <memory>
#include <vector>
using namespace dect2;
using namespace dect2::dvbc2;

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

// packet n: its number in bytes 4..7, the rest follows from it
static void packet(uint32_t n, uint8_t* p) {
    uint32_t st = (n * 2654435761u) ^ 0x9e3779b9u;
    p[0] = 0x47; p[1] = 1; p[2] = 7; p[3] = (uint8_t)(0x10 | (n & 15));
    for (int i = 0; i < 4; i++) p[4 + i] = (uint8_t)(n >> (24 - 8 * i));
    for (int i = 8; i < 188; i++) { st = st * 1664525u + 1013904223u; p[i] = (uint8_t)(st >> 24); }
}

struct Result { double ns = 0; long good = 0, bad = 0; };   // ns for each sample; packets

static Result receive(int mod, double snrDb, double secs) {
    GenConfig c = defaultSystem(1, 155038);
    c.slices[0].plps[0].mod = mod; c.slices[0].plps[0].cod = 4; c.slices[0].plps[0].fecType = 1;   // 5/6
    auto n = std::make_shared<uint32_t>(0);
    c.slices[0].plps[0].ts = [n](uint8_t* p) { packet((*n)++, p); };
    c.snrDb = snrDb; c.cfoHz = 300;
    std::vector<cf32> x((size_t)(secs * kSampleRate));
    { Generator g(c); g.generate(x.data(), x.size()); }
    Result r;
    Dvbc2Receiver rx;
    rx.setBlocking(true);
    rx.setPacketCallback([&r](const uint8_t* p, size_t count, double) {
        uint8_t w[188];
        for (size_t i = 0; i < count; i++, p += 188) {
            packet((uint32_t)p[4] << 24 | (uint32_t)p[5] << 16 | (uint32_t)p[6] << 8 | p[7], w);
            (memcmp(w, p, 188) == 0 ? r.good : r.bad)++;
        }
    });
    rx.setCenterHz(155038 * kCarrierSpacingHz);
    rx.configure(kSampleRate);
    const double t0 = processCpuSecs();
    for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
    rx.flush();
    r.ns = (processCpuSecs() - t0) * 1e9 / (double)x.size();
    return r;
}

int main() {
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    const double chain = chainNs();
    // the limits: about twice what was measured on a Mac
    const struct { int mod; double snr; long packets; double most; } cases[] = {{3, 35, 24000, 80}, {4, 40, 30000, 100}, {5, 46, 36000, 140}};
    for (const auto& k : cases) {
        const Result r = receive(k.mod, k.snr, 0.8);
        printf("  %s: a sample costs %.1f products of %.2f ns (%ld packets, %ld bad)\n", modName(k.mod), r.ns / chain, chain, r.good, r.bad);
        CHECK(r.good > k.packets && r.bad == 0, "%s: %ld good packets and %ld bad ones", modName(k.mod), r.good, r.bad);
        CHECK(r.ns / chain < k.most * room, "%s: a sample costs %.1f products", modName(k.mod), r.ns / chain);
    }
    return testSummary("dvbc2 cost");
}
