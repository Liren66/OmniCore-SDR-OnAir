// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the nRF24 receiver costs on noise and with traffic, against a chain of dependent products timed in the same program: the ratio says little
// about the machine and much about the code. The burst detector must work on a few power values, not on every sample, and a burst must be
// demodulated only at the data rates that its length allows.
#include "dect2/nrf24/nrf24_gen.h"
#include "dect2/nrf24/nrf24_rx.h"
#include "dect2/nrf24/nrf24_tel.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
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

static std::vector<cf32> signal(int kbps, double gapSec, double sec) {
    Nrf24GenConfig c;
    c.rateKbps = kbps; c.dialOffsetHz = -1.5e6; c.ebn0Db = 20; c.gapSec = gapSec; c.seed = 7;
    if (kbps) c.frames = nrf24TestFrames(0);
    else c.rateKbps = 1000;
    std::vector<cf32> x((size_t)(sec * c.rate));
    Nrf24Generator(c).generate(x.data(), x.size());
    return x;
}

static Nrf24Telemetry result(const std::vector<cf32>& x, size_t block) {
    Nrf24Receiver rx;
    rx.configure(8e6);
    rx.setSignalOffset(-1.5e6);
    for (size_t i = 0; i < x.size(); i += block) rx.feed(&x[i], std::min(block, x.size() - i));
    rx.flush();
    Nrf24Telemetry t;
    rx.telemetry(t, 0);
    return t;
}

static double sampleNs(const std::vector<cf32>& x) {
    Nrf24Receiver rx;
    rx.configure(8e6);
    rx.setSignalOffset(-1.5e6);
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
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    const double chain = chainNs();
    const std::vector<cf32> idle = signal(0, 1e9, 0.5);
    const Nrf24Telemetry quiet = result(idle, 16384);
    CHECK(quiet.bursts == 0 && quiet.blocksOk == 0, "noise: %llu bursts, %llu frames", (unsigned long long)quiet.bursts, (unsigned long long)quiet.blocksOk);
    const double q = sampleNs(idle) / chain;
    printf("  one product %.2f ns; a sample of noise costs %.2f products\n", chain, q);
    CHECK(q < 4 * room, "a sample of noise costs %.2f products", q);
    for (int kbps : {250, 1000, 2000}) {
        const std::vector<cf32> busy = signal(kbps, 0.001, 0.5);
        const Nrf24Telemetry t = result(busy, 16384), u = result(busy, 333);
        CHECK(t.bursts > 200 && t.blocksOk >= t.bursts * 3 / 5, "%d kbit/s: %llu frames in %llu bursts", kbps, (unsigned long long)t.blocksOk, (unsigned long long)t.bursts);
        CHECK(t.blocksOk == u.blocksOk && t.bursts == u.bursts, "%d kbit/s: another block size gives %llu frames, not %llu", kbps, (unsigned long long)u.blocksOk, (unsigned long long)t.blocksOk);
        const double c = sampleNs(busy) / chain;
        printf("  %4d kbit/s: %llu frames in %llu bursts, a sample costs %.2f products\n", kbps, (unsigned long long)t.blocksOk, (unsigned long long)t.bursts, c);
        CHECK(c < 10 * room, "%d kbit/s: a sample costs %.2f products", kbps, c);
    }
    return testSummary("nrf24 cost");
}
