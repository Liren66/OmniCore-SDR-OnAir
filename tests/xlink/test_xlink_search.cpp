// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The burst search of the HT receiver rests on noise (one look every 16 samples) and wakes for a burst. It must trigger exactly where a search of
// every sample does: that search is written out here as the reference. Weak training fields at every place against the steps, carrier offsets at
// the edges, impulses, a carrier in the band, any block size; then whole frames after a long rest, and what a sample of noise costs.
#include "dect2/common/stable_random.h"
#include "dect2/wifi/wifi_proto.h"
#include "dect2/xlink/ht_phy.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::xlink::ht;

// Triggers of a search of every sample; it goes on 800 samples behind each, which count for the noise level (no frame follows the training fields here)
static uint64_t reference(const std::vector<cf32>& x) {
    using cd = std::complex<double>;
    uint64_t count = 0;
    double floorP = 1e30;
    int run = 0;
    for (size_t m = 98; m < x.size(); m++) {
        cd c = 0;
        double p = 0;
        for (size_t i = m - 79; i <= m; i++) { p += (double)std::norm(x[i]); c += cd(x[i - 16]) * std::conj(cd(x[i])); }
        if (p > 1e-12) floorP = std::min(floorP * 1.0001, p);
        run = p > 1e-12 && std::norm(c) > 0.5 * p * p && p > 2.5 * floorP ? run + 1 : 0;
        if (run == 24) { count++; run = 0; m += 799; floorP *= std::pow(1.0001, 800); }
    }
    return count;
}

static uint64_t triggers(const std::vector<cf32>& x, size_t block) {
    HtRx rx;
    for (size_t i = 0; i < x.size(); i += block) rx.feed(&x[i], std::min(block, x.size() - i));
    return rx.stats().triggers;
}

static std::vector<uint8_t> frame(int n, std::mt19937& g) {
    std::vector<uint8_t> f((size_t)n);
    for (uint8_t& v : f) v = (uint8_t)g();
    const uint32_t c = wifi::crc32(f.data(), f.size());
    for (int i = 0; i < 4; i++) f.push_back((uint8_t)(c >> (8 * i)));
    return f;
}

static void add(std::vector<cf32>& x, size_t at, const cf32* s, size_t n, double amp, double cfo) {
    for (size_t i = 0; i < n; i++) x[at + i] += s[i] * std::polar((float)amp, (float)std::remainder(2 * 3.14159265358979 * cfo / kRate * (double)i, 2 * 3.14159265358979));
}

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

int main() {
    std::mt19937 g(11);
    dect2::normal_distribution<float> d(0, std::sqrt(0.5f));
    std::vector<cf32> noise(1 << 20);
    for (cf32& v : noise) v = cf32(d(g), d(g));
    const std::vector<cf32> ppdu = htPpdu(frame(100, g), 0);

    const char* kinds[4] = {"noise", "impulses", "a carrier in the band", "a dropout"};
    const size_t blocks[6] = {1, 7, 16, 333, 4096, 1 << 20};
    for (int kind = 0; kind < 4; kind++) {
        std::vector<cf32> x(noise.begin(), noise.begin() + 400000);
        int sent = 0;
        for (size_t at = 3000; at + 2000 < x.size(); at += 1501, sent++)     // 1501: each burst one sample further against the steps
            add(x, at, ppdu.data(), 160, std::pow(10.0, (3 + sent % 5) / 20.0), sent % 3 == 0 ? 0 : sent % 3 == 1 ? 620e3 : -620e3);
        if (kind == 1) for (size_t i = 0; i < x.size(); i++) if (i % 20000 < 400) x[i] += noise[i + 500000] * 100.f;
        if (kind == 2) for (size_t i = 0; i < x.size(); i++) x[i] += std::polar(0.7f, (float)std::fmod(0.9 * (double)i, 2 * 3.14159265358979));
        if (kind == 3) for (size_t i = 200000; i < 200300; i++) x[i] = cf32(std::nanf(""), 1.f);      // counts as zero
        std::vector<cf32> clean = x;
        for (cf32& v : clean) if (!std::isfinite(v.real())) v = cf32(0, 0);
        const uint64_t want = reference(clean);
        printf("  %s: %d bursts, %llu triggers\n", kinds[kind], sent, (unsigned long long)want);
        CHECK(want > 20 && want < (uint64_t)sent, "%s: the bursts are not near the threshold", kinds[kind]);
        for (size_t b : blocks) { const uint64_t got = triggers(x, b); CHECK(got == want, "%s, blocks of %zu: %llu triggers, a search of every sample has %llu", kinds[kind], b, (unsigned long long)got, (unsigned long long)want); }
    }

    // samples the radio lost come as zeros: they are not the noise level, else a steady carrier would trigger the search for ever after
    {
        std::vector<cf32> x(noise.begin(), noise.begin() + 600000);
        for (size_t i = 100000; i < 100200; i++) x[i] = cf32(0, 0);
        for (size_t i = 150000; i < x.size(); i++) x[i] += std::polar(3.f, (float)std::fmod(0.9 * (double)i, 2 * 3.14159265358979));
        const uint64_t got = triggers(x, 4096);
        printf("  a carrier after lost samples: %llu triggers\n", (unsigned long long)got);
        CHECK(got < 60, "a steady carrier after lost samples triggers %llu times", (unsigned long long)got);   // about 20 until its level is learnt
    }

    // whole frames, the first after 0.8 s of noise, the last up to the end of the samples
    {
        HtRx rx;
        std::vector<std::vector<uint8_t>> got, sent;
        rx.setCallback([&](const uint8_t* m, size_t n, const HtInfo&) { got.emplace_back(m, m + n); });
        for (int r = 0; r < 16; r++) rx.feed(noise.data(), noise.size());
        for (int k = 0; k < 32; k++) {
            const std::vector<uint8_t> f = frame(60 + 5 * k, g);
            const std::vector<cf32> s = htPpdu(f, k % 4, k & 1);
            const size_t before = 2000 + (size_t)k;
            std::vector<cf32> x(noise.begin() + 1000 * k, noise.begin() + 1000 * k + (std::ptrdiff_t)(before + s.size() + 4));
            add(x, before, s.data(), s.size(), std::pow(10.0, 22 / 20.0), k % 3 == 0 ? 0 : k % 3 == 1 ? 600e3 : -600e3);
            rx.feed(x.data(), x.size());
            sent.emplace_back(f.begin(), f.end() - 4);
            CHECK(got.size() == sent.size(), "frame %d is not out with its last sample", k);
        }
        CHECK(got == sent, "%zu frames of %zu", got.size(), sent.size());
    }

    const double chain = chainNs();
    HtRx rx;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) { for (size_t i = 0; i < noise.size(); i += 16384) rx.feed(&noise[i], 16384); n += (double)noise.size(); t = threadCpuSecs(); }
    const double cost = (t - t0) / n * 1e9 / chain;
    printf("  one product %.2f ns; a sample of noise costs %.2f products\n", chain, cost);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 3;
#endif
    CHECK(cost < 2.5 * room, "a sample of noise costs %.2f products", cost);   // measured on a Mac: 1.1; 7 when every sample was searched
    return testSummary("xlink search");
}
