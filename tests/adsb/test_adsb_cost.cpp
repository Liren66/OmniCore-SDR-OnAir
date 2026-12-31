// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the ADS-B demodulator costs, on noise and with traffic, against a yardstick timed beside it: a chain of products that each wait for the
// one before, one per sample. And the same messages come out, to the last digit, whatever the size of the blocks fed, also with samples that are
// not numbers between them.
#include "dect2/adsb/adsb_demod.h"
#include "dect2/adsb/adsb_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <limits>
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
    std::vector<AdsbTx> tx;
    if (aircraft > 0) { AdsbAirspaceConfig c; c.aircraft = aircraft; c.seed = 3; AdsbAirspace a(c); a.run((double)n / kRate, tx); }
    AdsbMixer mix(kRate);
    for (const AdsbTx& t : tx) mix.add(t);
    AdsbNoise noise(kRate, 0, 30, 0.1, 5);
    std::vector<cf32> x(n);
    for (size_t i = 0; i < n; i += 65536) { const size_t k = std::min<size_t>(65536, n - i); mix.render(&x[i], k); noise.add(&x[i], k); }
    return x;
}

// a good frame by its checksum alone (long and short squitters)
static bool good(const AdsbRaw& r) {
    const int df = r.bytes[0] >> 3;
    return (df == 17 && adsb::crc24(r.bytes, 112) == 0) || (df == 11 && adsb::crc24(r.bytes, 56) == 0);
}

struct Got { double t; std::array<uint8_t, 14> b; float level, snr; bool operator==(const Got&) const = default; };

static std::vector<Got> messages(const std::vector<cf32>& x, size_t block) {
    AdsbDemod d;
    std::vector<Got> out;
    d.setSink([&](AdsbRaw& r, bool) {
        if (!good(r)) return false;
        Got g{r.timeSec, {}, r.levelDbfs, r.snrDb};
        std::memcpy(g.b.data(), r.bytes, 14);
        out.push_back(g);
        return true;
    });
    d.configure(kRate);
    for (size_t i = 0; i < x.size(); i += block) d.feed(&x[i], std::min(block, x.size() - i));
    return out;
}

int main() {
    // 3.4 on noise and 5.4 with traffic on an Apple processor; working out everything for every sample cost 10.4 and 11.8
#ifdef __APPLE__
    const double limits[2] = {6.8, 10.8};
#else
    const double limits[2] = {20.4, 32.4};   // compilers and processors differ in what a product and a vector cost
#endif
    const size_t n = 65536 * 61;   // 1 s
    const std::vector<cf32> noise = signal(0, n);
    std::vector<cf32> traffic = signal(12, n);
    for (int c = 0; c < 2; c++) {
        const std::vector<cf32>& x = c ? traffic : noise;
        double best = 1e9;
        for (int r = 0; r < 3; r++) {
            AdsbDemod d;
            d.setSink([](AdsbRaw& raw, bool) { return good(raw); });
            d.configure(kRate);
            // rounds of the same signal until at least 0.4 s of CPU went into it
            size_t fed = 0;
            const double t0 = threadCpuSecs();
            double t = 0;
            while (t < 0.45) { for (size_t i = 0; i < n; i += 32768) d.feed(&x[i], std::min<size_t>(32768, n - i)); fed += n; t = threadCpuSecs() - t0; }
            size_t products = fed;
            double ref = yardstick(products);
            while (ref < 0.4) { products *= 2; ref = yardstick(products); }
            best = std::min(best, (t / (double)fed) / (ref / (double)products));
        }
        const char* name = c ? "traffic" : "noise";
        printf("  %s: %.2f dependent products a sample (limit %.1f)\n", name, best, limits[c]);
        CHECK(best < limits[c], "the demodulator costs %.2f products a sample on %s", best, name);
    }

    // the same messages whatever the block size, with broken samples among the good ones
    for (size_t i = 100000; i < traffic.size(); i += 333333) {
        traffic[i] = cf32(std::numeric_limits<float>::quiet_NaN(), 0.1f);
        traffic[i + 1] = cf32(0.1f, std::numeric_limits<float>::infinity());
    }
    const std::vector<Got> want = messages(traffic, traffic.size());
    CHECK(want.size() > 40, "only %zu messages", want.size());
    CHECK(!want.empty() && want.back().t > 0.8, "the messages stop after a broken sample");
    for (size_t block : {(size_t)1, (size_t)333, (size_t)512, (size_t)20000}) CHECK(messages(traffic, block) == want, "blocks of %zu: other messages", block);
    return testSummary("adsb_cost");
}
