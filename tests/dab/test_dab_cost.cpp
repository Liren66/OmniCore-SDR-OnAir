// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the DAB receiver costs on noise alone, where it only has to notice that a null symbol has appeared, against a chain of dependent products
// timed in the same program: the ratio says little about the machine and much about the code. Also: a station that comes up after the noise is
// found at once, and a stretch of lost samples (zeros) does not make the impulse blanker blank the signal behind it.
#include "dect2/common/stable_random.h"
#include "dect2/dab/dab.h"
#include "dect2/dab/dab_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;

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

// unit noise that does not repeat: pieces of a long table from anywhere in it
struct Noise {
    std::mt19937 rng{7};
    std::vector<float> table;
    size_t at = 0, left = 0;
    Noise() : table(1 << 21) { dect2::normal_distribution<float> g(0.f, 1.f); for (float& v : table) v = g(rng); }
    cf32 next() {
        if (!left) { left = 1500; at = rng() % (table.size() - 3000); }
        left--; at += 2;
        return cf32(table[at - 2], table[at - 1]);
    }
};

static void feedAll(DabReceiver& rx, const std::vector<cf32>& x) {
    for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
}

static std::vector<cf32> station(Noise& noise, int frames) {   // 12 dB over the noise
    dabgen::TxConfig c;
    c.utcSeconds = 1700000000; c.eid = 0xCE15;
    dabgen::TxService s;
    s.sid = 0xCE01; s.label = "Service"; s.subId = 1; s.bitrate = 64;
    c.services.push_back(s);
    dabgen::Transmitter tx(c);
    std::vector<cf32> x, f;
    for (int k = 0; k < frames; k++) { tx.nextFrame(f); x.insert(x.end(), f.begin(), f.end()); }
    double p = 0;
    for (const cf32& v : x) p += std::norm(v);
    const float a = (float)std::sqrt(p / (double)x.size() / 2 * std::pow(10.0, -1.2));
    for (cf32& v : x) v += a * noise.next();
    return x;
}

static double noiseNs(Noise& noise, double rate) {   // for each sample: the smallest of three stretches of 2 s, after 1 s
    DabReceiver rx;
    rx.configure(rate);
    rx.audio().setSilent(true);
    std::vector<cf32> x((size_t)(rate * 0.25));
    double best = 1e300, cpu = 0;
    for (int k = 0; k < 28; k++) {
        for (cf32& v : x) v = 0.1f * noise.next();
        const double t0 = processCpuSecs();
        feedAll(rx, x);
        if (k >= 4) cpu += processCpuSecs() - t0;
        if (k >= 4 && k % 8 == 3) { best = std::min(best, cpu * 1e9 / (8.0 * (double)x.size())); cpu = 0; }
    }
    DabTelemetry t;
    rx.telemetry(t, 0);
    CHECK(t.state == 0 && t.fibOk == 0, "noise at %.3f Msps: state %d, %llu FIBs", rate / 1e6, t.state, (unsigned long long)t.fibOk);
    CHECK(t.quietMs > 6000, "noise at %.3f Msps: %.0f ms searched without a null symbol", rate / 1e6, t.quietMs);
    return best;
}

int main() {
    Noise noise;
    const double chain = chainNs(), idle = noiseNs(noise, 2.048e6), wide = noiseNs(noise, 8e6);
    printf("  one product %.2f ns; a sample of noise costs %.2f products at 2.048 Msps, %.2f at 8 Msps\n", chain, idle / chain, wide / chain);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(idle / chain < 5.0 * room, "a sample of noise at 2.048 Msps costs %.2f products", idle / chain);
    CHECK(wide / chain < 3.0 * room, "a sample of noise at 8 Msps costs %.2f products", wide / chain);

    const std::vector<cf32> sig = station(noise, 14);
    {   // a station after 3 s of noise at its own noise level
        DabReceiver rx;
        rx.configure(2.048e6);
        rx.audio().setSilent(true);
        std::vector<cf32> x((size_t)(3 * 2.048e6));
        for (cf32& v : x) v = 0.05f * noise.next();
        feedAll(rx, x);
        feedAll(rx, sig);
        DabTelemetry t;
        rx.telemetry(t, 0);
        CHECK(t.state == 2 && t.frames >= 11 && t.fibBad == 0, "a station after noise: state %d, %llu of 14 frames, %llu bad FIBs", t.state, (unsigned long long)t.frames, (unsigned long long)t.fibBad);
    }
    {   // 1 s of zeros in the middle of a signal
        DabReceiver rx;
        rx.configure(2.048e6);
        rx.audio().setSilent(true);
        feedAll(rx, sig);
        feedAll(rx, std::vector<cf32>(2048000));
        feedAll(rx, sig);
        DabTelemetry t;
        rx.telemetry(t, 0);
        CHECK(t.state == 2 && t.impulses < 1000, "a signal behind zeros: state %d, %llu samples blanked", t.state, (unsigned long long)t.impulses);
    }
    return testSummary("dab cost");
}
