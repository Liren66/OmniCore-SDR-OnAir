// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the search for Mode A / C replies costs, on noise and among traffic, against a yardstick timed beside it: a chain of products that each
// wait for the one before, one per sample. Measuring a window at every eighth of a microsecond cost 9 of them per sample; looking at the
// largest power of every 16 samples first costs under 2. And the same replies come out, to the last digit, whatever the size of the blocks
// fed, also with samples that are not numbers between them.
#include "dect2/common/stable_random.h"
#include "dect2/modeac/modeac_dsp.h"
#include "dect2/modeac/modeac_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;

static const double kRate = 4e6;
static volatile float gSink = 0;

static double yardstick(size_t products) {
    const float up = 1.0000001f + gSink * 0.f;
    const double t0 = threadCpuSecs();
    float v = 1.f;
    for (size_t i = 0; i < products; i++) v *= up;
    const double t = threadCpuSecs() - t0;
    gSink = v > 1e30f ? 1.f : 0.f;
    return t;
}

static std::vector<cf32> signal(int aircraft, size_t n) {
    ModeAcGenConfig c; c.rate = kRate; c.aircraft = aircraft; c.seed = 3; c.replyRate = 5;
    ModeAcGenerator g(c);
    std::vector<cf32> x(n);
    for (size_t i = 0; i < n; i += 65536) g.generate(&x[i], std::min<size_t>(65536, n - i));
    return x;
}

struct Got { double t; uint16_t bits; bool spi; float level, snr; bool operator==(const Got&) const = default; };

static std::vector<Got> replies(const std::vector<cf32>& x, size_t block) {
    ModeAcDemod d;
    std::vector<Got> out;
    d.setSink([&](const ModeAcDemod::Raw& r) { out.push_back({r.timeSec, r.bits, r.spi, r.levelDbfs, r.snrDb}); });
    d.configure(kRate);
    for (size_t i = 0; i < x.size(); i += block) d.feed(&x[i], std::min(block, x.size() - i));
    return out;
}

int main() {
#ifdef __APPLE__
    const double limit = 3.5;
#else
    const double limit = 10.5;   // compilers and processors differ in what a product and a vector cost
#endif
    const size_t n = 65536 * 122;   // 2 s
    std::vector<cf32> noise = signal(0, n), traffic = signal(12, n);
    for (const auto* x : {&noise, &traffic}) {
        double best = 1e9;
        for (int r = 0; r < 3; r++) {
            ModeAcDemod d;
            d.configure(kRate);
            // rounds of the same signal until at least 0.4 s of CPU went into it
            size_t fed = 0;
            const double t0 = threadCpuSecs();
            double t = 0;
            while (t < 0.45) { for (size_t i = 0; i < n; i += 32768) d.feed(&(*x)[i], std::min<size_t>(32768, n - i)); fed += n; t = threadCpuSecs() - t0; }
            size_t products = fed;
            double ref = yardstick(products);
            while (ref < 0.4) { products *= 2; ref = yardstick(products); }
            best = std::min(best, (t / (double)fed) / (ref / (double)products));
        }
        const char* name = x == &noise ? "noise" : "traffic";
        printf("  %s: %.2f dependent products a sample (limit %.1f)\n", name, best, limit);
        CHECK(best < limit, "the reply search costs %.2f products a sample on %s", best, name);
    }

    // the same replies whatever the block size, with broken samples among the good ones
    traffic.resize(4000000);
    for (size_t i = 100000; i < traffic.size(); i += 333333) {
        traffic[i] = cf32(std::numeric_limits<float>::quiet_NaN(), 0.1f);
        traffic[i + 1] = cf32(0.1f, std::numeric_limits<float>::infinity());
    }
    const std::vector<Got> want = replies(traffic, traffic.size());
    CHECK(want.size() > 40, "only %zu replies", want.size());
    CHECK(!want.empty() && want.back().t > 0.8, "the replies stop after a broken sample");
    for (size_t block : {(size_t)1, (size_t)333, (size_t)512, (size_t)20000}) CHECK(replies(traffic, block) == want, "blocks of %zu: other replies", block);
    return testSummary("modeac_cost");
}
