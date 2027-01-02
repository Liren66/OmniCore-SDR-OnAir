// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the DJI receiver costs with a drone's burst train on the air (1 ms of OFDM every 2 ms) and on noise alone, per input sample, against a chain of
// dependent products timed in the same program: the ratio says little about the machine and much about the code.
#include "dect2/dji/dji_gen.h"
#include "dect2/dji/dji_rx.h"
#include "dect2/dji/dji_tel.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <cstdio>
#include <ctime>
#include <memory>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static double cpuSec() { return (double)std::clock() / CLOCKS_PER_SEC; }

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = cpuSec();
    double t = t0;
    while (t - t0 < 0.4) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = cpuSec();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static double feedNs(const std::vector<cf32>& x, uint64_t& bursts) {
    DjiReceiver r;
    r.configure(20e6);
    double n = 0;
    const double t0 = cpuSec();
    double t = t0;
    while (t - t0 < 0.5) {
        for (size_t i = 0; i < x.size(); i += 65536) r.feed(&x[i], std::min<size_t>(65536, x.size() - i));
        n += (double)x.size();
        t = cpuSec();
    }
    DjiTelemetry tel;
    bursts = r.telemetry(tel, 0) ? tel.burstsTotal : 0;
    return (t - t0) / n * 1e9;
}

int main() {
    std::vector<cf32> x(4000000);
    SynthConfig sc;
    sc.modeOpt[0] = 2; sc.snrDb = 25;
    makeDjiSynth(sc, 20e6)->generate(x.data(), x.size());
    uint64_t bursts = 0, none = 0;
    const double chain = chainNs(), sig = feedNs(x, bursts) / chain;
    std::fill(x.begin(), x.end(), cf32(0, 0));
    genutil::NoiseSource(3).add(x.data(), x.size(), 0.05f);
    const double idle = feedNs(x, none) / chain;
    printf("  one product %.2f ns; a sample costs %.2f products with a burst train (%llu bursts), %.2f on noise\n", chain, sig, (unsigned long long)bursts, idle);
    CHECK(bursts > 90 && none == 0, "bursts seen: %llu, on noise %llu", (unsigned long long)bursts, (unsigned long long)none);
    // measured: 2.5 and 0.5 with clang on a Mac, 7.5 and 1.3 with GCC on Linux and ARM, 10.9 and 2.1 on Windows; the receiver before 5.9 took about four times as much
#ifdef __APPLE__
    const double mostSig = 6.0, mostIdle = 1.0;
#else
    const double mostSig = 18.0, mostIdle = 2.8;
#endif
    CHECK(sig < mostSig, "a sample with a burst train costs %.2f products", sig);
    CHECK(idle < mostIdle, "a sample of noise costs %.2f products", idle);
    printf(fails ? "dji cost: %d FAILED\n" : "dji cost: all passed\n", fails);
    return fails ? 1 : 0;
}
