// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN FAN receiver under impulse noise (ignition, switches): strong noise of 20 microseconds every 10 ms, 40 dB over the signal's mean power. An impulse
// costs the frames it hits, not the ones around it: the channels' noise floors must not follow it. And noise that rises for good is learnt as before.
#include "dect2/common/stable_random.h"
#include "dect2/wisun/wisun_gen.h"
#include "dect2/wisun/wisun_rx.h"
#include "dect2/wisun/wisun_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, fmt, ...) do { if (!(c)) { printf("FAIL line %d: " fmt "\n", __LINE__ __VA_OPT__(,) __VA_ARGS__); fails++; } } while (0)   // Flawfinder: ignore (the format is a literal)

static constexpr double kRate = 20e6;

static uint64_t receive(const std::vector<cf32>& x, size_t block) {
    WisunReceiver rx;
    rx.setCenterHz(921.5e6);
    rx.configure(kRate);
    for (size_t i = 0; i < x.size(); i += block) rx.feed(x.data() + i, std::min(block, x.size() - i));
    rx.flush();
    WisunTelemetry t;
    rx.telemetry(t, 0);
    return t.blocksOk;
}

int main() {
    std::vector<WisunGenFrame> frames;
    double secs = 0.01;
    for (int i = 0; i < 2; i++)
        for (WisunGenFrame f : wisunTestSchedule(921.5, 6.0)) {
            f.ampScale = 1;
            secs += (double)(wisunPpduBits(f).size() + 2) / f.bitRate + f.gapSec;
            frames.push_back(f);
        }
    WisunGenConfig c;
    c.rate = kRate; c.snrDb = 99; c.loop = false; c.frames = frames;
    WisunGenerator g(c);
    std::vector<cf32> clean((size_t)(secs * kRate));
    g.generate(clean.data(), clean.size());
    double power = 0;
    for (const cf32& v : clean) power += std::norm(v);
    power /= (double)clean.size();
    const float noise = (float)std::sqrt(c.amp * c.amp / std::pow(10.0, 1.5) * kRate / 400e3 / 2);   // 15 dB in 400 kHz
    const float strike = (float)std::sqrt(power * 1e4 / 2);
    uint64_t with = 0, without = 0, risen = 0;
    const int seeds = 10;
    for (int seed = 1; seed <= seeds; seed++) {
        std::mt19937 rng((unsigned)seed);
        dect2::normal_distribution<float> nd;
        std::vector<cf32> x = clean;
        for (cf32& v : x) { const float a = nd(rng), b = nd(rng); v += cf32(noise * a, noise * b); }
        without += receive(x, 65536);
        if (seed <= 3) {   // the noise 9 dB lower for the first 20 ms (the radio's gain): the floors follow it up, the frames after that are there
            std::vector<cf32> y(400000);
            for (cf32& v : y) { const float a = nd(rng), b = nd(rng); v = cf32(0.35f * noise * a, 0.35f * noise * b); }
            y.insert(y.end(), x.begin(), x.end());
            risen += receive(y, 65536);
        }
        for (double t = 3e-3 + seed * 0.93e-3; t + 1e-3 < secs; t += 10e-3)
            for (size_t i = (size_t)(t * kRate), e = i + 400; i < e; i++) { const float a = nd(rng), b = nd(rng); x[i] += cf32(strike * a, strike * b); }
        const uint64_t ok = receive(x, 65536);
        with += ok;
        if (seed == 1) CHECK(receive(x, 7777) == ok, "the result depends on the block size");
    }
    const uint64_t all = (uint64_t)seeds * frames.size();
    printf("  of %llu frames: %llu without impulses, %llu with; %llu of %llu after the noise has risen\n", (unsigned long long)all, (unsigned long long)without,
           (unsigned long long)with, (unsigned long long)risen, (unsigned long long)(3 * frames.size()));
    CHECK(without * 100 >= all * 97, "%llu of %llu frames without impulses", (unsigned long long)without, (unsigned long long)all);
    CHECK(with * 100 >= all * 55, "%llu of %llu frames with impulses", (unsigned long long)with, (unsigned long long)all);
    CHECK(risen * 100 >= 3 * frames.size() * 90, "%llu frames after the noise has risen", (unsigned long long)risen);
    if (!fails) printf("wisun impulse: all passed\n");
    return fails ? 1 : 0;
}
