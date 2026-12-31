// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the Wi-SUN receiver costs at its usual 20 Msps on noise and with ten nodes sending at once, against a chain of dependent products timed in the same
// program. The ratio says little about the machine and much about the code: with each channel filtered out of the wide input by itself the traffic cost
// more than the bound here.
#include "dect2/common/stable_random.h"
#include "dect2/wisun/wisun_gen.h"
#include "dect2/wisun/wisun_rx.h"
#include "dect2/wisun/wisun_tel.h"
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
    while (t - t0 < 0.3) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static constexpr double kRate = 20e6;
static constexpr int kFrames = 20;   // of each node

// 0.2 s: `nodes` nodes, each hopping over the 400 kHz channels, a frame of 100 bytes every 9 ms; noise 25 dB below them in a channel
static std::vector<cf32> signal(int nodes) {
    std::vector<cf32> s((size_t)(0.2 * kRate)), x(s.size());
    std::mt19937 rng(3);
    for (int k = 0; k < nodes; k++) {
        WisunGenConfig c;
        c.rate = kRate; c.snrDb = 99; c.amp = 0.05; c.leadSec = 0.002 + 0.0001 * k; c.loop = false;
        for (int i = 0; i < kFrames; i++) {
            WisunGenFrame f;
            f.mhz = 916.2 + 0.4 * ((k * 4 + i * 7) % 27);
            f.gapSec = 0.0026;
            f.mpdu = {0x41, 0xd8};
            while (f.mpdu.size() < 100) f.mpdu.push_back((uint8_t)rng());
            c.frames.push_back(f);
        }
        WisunGenerator(c).generate(x.data(), x.size());
        for (size_t i = 0; i < s.size(); i++) s[i] += x[i];
    }
    dect2::normal_distribution<float> g(0.f, 1.f);
    std::vector<float> noise(1 << 20);
    for (float& v : noise) v = g(rng);
    const float a = (float)(0.05 * std::sqrt(std::pow(10.0, -2.5) * kRate / 400e3 / 2));
    size_t j = 0;
    for (cf32& v : s) { v += cf32(noise[j] * a, noise[j + 1] * a); j = j + 3 < noise.size() ? j + 2 : rng() % 1000; }
    return s;
}

struct Result { double ns = 1e9; uint64_t frames = 0; };   // for each sample, the smallest of three runs

static Result receive(int nodes) {
    const std::vector<cf32> s = signal(nodes);
    Result r;
    for (int run = 0; run < 3; run++) {
        WisunReceiver rx;
        rx.setCenterHz(921.5e6);
        rx.configure(kRate);
        const double t0 = processCpuSecs();
        for (size_t i = 0; i < s.size(); i += 65536) rx.feed(&s[i], std::min<size_t>(65536, s.size() - i));
        rx.flush();
        r.ns = std::min(r.ns, (processCpuSecs() - t0) * 1e9 / (double)s.size());
        WisunTelemetry t;
        rx.telemetry(t, 0);
        r.frames = t.blocksOk;
    }
    return r;
}

int main() {
    const double chain = chainNs();
    const Result idle = receive(0), busy = receive(10);
    printf("  one product %.2f ns; a sample costs %.1f products on noise, %.1f with ten nodes (%llu of %d frames)\n", chain, idle.ns / chain, busy.ns / chain,
           (unsigned long long)busy.frames, 10 * kFrames);
    CHECK(idle.frames == 0, "%llu frames on noise", (unsigned long long)idle.frames);
    CHECK(busy.frames >= 10 * kFrames * 9 / 10, "%llu of %d frames", (unsigned long long)busy.frames, 10 * kFrames);
    // measured on a Mac: 1.0 and 20; 29 with each channel taken out by itself
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(idle.ns / chain < 3 * room, "a sample of noise costs %.1f products", idle.ns / chain);
    CHECK(busy.ns / chain < 24 * room, "a sample with ten nodes costs %.1f products", busy.ns / chain);
    return testSummary("wisun cost");
}
