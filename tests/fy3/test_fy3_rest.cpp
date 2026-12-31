// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The FY-3 receivers rest on noise, and a signal that begins after it is received all the same: after 3 s of noise at the start, after a gap of
// 1.2 s, and with impulses 60 dB over the noise.
#include "dect2/common/stable_random.h"
#include "dect2/fy3/fy3_gen.h"
#include "dect2/fy3/fy3_rx.h"
#include "../common/test_util.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;

struct Bench {
    int product; double rate, symbolRate;
    Fy3Generator gen;
    Fy3Receiver rx;
    std::mt19937 rng{7};
    dect2::normal_distribution<float> nd{0, 1};
    std::vector<cf32> x = std::vector<cf32>(65536);
    float noise = 0;
    int64_t at = 0;
    static Fy3GenConfig config(int product, double rate) { Fy3GenConfig g; g.product = product; g.rate = rate; g.snrDb = 99; g.cfoHz = 15000; g.seed = 3; return g; }
    Bench(int p, double r) : product(p), rate(r), symbolRate(p ? 18.7e6 : 2.6e6), gen(config(p, r)), rx(p) {
        rx.configure(r);
        gen.generate(x.data(), x.size());
        double e = 0;
        for (const cf32& z : x) e += std::norm(z);
        noise = (float)std::sqrt(e / (double)x.size() * rate / symbolRate / std::pow(10, 0.8) / 2);   // Es/N0 8 dB
    }
    // good frames of so many seconds
    uint64_t play(double seconds, bool signal, bool impulses = false) {
        const uint64_t before = frames();
        for (int64_t end = at + (int64_t)(seconds * rate); at < end;) {
            gen.generate(x.data(), x.size());
            for (cf32& z : x) {
                const float re = nd(rng), im = nd(rng), g = impulses && at % (int64_t)(0.05 * rate) < (int64_t)(20e-6 * rate) ? 1000 * noise : noise;
                z = (signal ? z : cf32(0, 0)) + cf32(re * g, im * g);
                at++;
            }
            rx.feed(x.data(), x.size());
        }
        return frames() - before;
    }
    uint64_t frames() { Fy3Telemetry t; rx.telemetry(t, 0); return t.blocksOk; }
    double sent(double seconds) const { return seconds * symbolRate / (product ? 8192 : 8192 * 2 / 3.0); }
};

int main() {
    for (const int product : {0, 1}) {
        const char* name = product ? "MPT" : "AHRPT";
        const double rate = product ? 20e6 : 6e6;
        Bench b(product, rate);
        const uint64_t none = b.play(3, false);
        const double worked = 1 - (double)b.rx.idleInputSamples() / (double)b.at;
        // 0.3 s may be lost, and the last report is up to 0.25 s old
        const uint64_t first = b.play(1, true), gap = b.play(1.2, false), again = b.play(1, true);
        printf("  %s: %.1f %% of the noise worked on, %llu frames after 3 s of noise, %llu after a gap of 1.2 s (%.0f a second)\n", name, 100 * worked, (unsigned long long)first, (unsigned long long)again, b.sent(1));
        CHECK(none == 0, "%s: %llu frames in noise", name, (unsigned long long)none);
        CHECK(worked < 0.08, "%s: %.1f %% of the noise worked on", name, 100 * worked);
        CHECK((double)first > b.sent(0.4), "%s: %llu frames after 3 s of noise", name, (unsigned long long)first);
        CHECK((double)again > b.sent(0.4), "%s: %llu frames after the gap (%llu in it)", name, (unsigned long long)again, (unsigned long long)gap);
        Bench i(product, rate);
        const uint64_t good = i.play(1, true, true);
        printf("  %s: %llu frames with impulses\n", name, (unsigned long long)good);
        CHECK((double)good > i.sent(0.4), "%s: %llu frames with impulses", name, (unsigned long long)good);
    }
    return testSummary("fy3 rest");
}
