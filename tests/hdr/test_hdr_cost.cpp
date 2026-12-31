// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the HD Radio receiver costs at 2 Msps where there is nothing for it: on noise, and on an FM station without digital sidebands (music
// and a held tone), against a chain of dependent products timed in the same program. The ratio says little about the machine and much about
// the code. A station that comes after the noise must still be found, and as soon as by a search that never rests.
#include "dect2/common/stable_random.h"
#include "dect2/hdr/hdr_gen.h"
#include "dect2/hdr/hdr_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;

static const double kRate = 2e6;
static std::mt19937 rng(7);
static dect2::normal_distribution<float> gauss(0.f, 1.f);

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

static void addNoise(std::vector<cf32>& x, float a) { for (cf32& v : x) v += cf32(a * gauss(rng), a * gauss(rng)); }

// an FM station: low-passed noise as music, or a 1 kHz tone, and the pilot
static std::vector<cf32> station(bool music, double secs) {
    std::vector<cf32> x((size_t)(secs * kRate));
    const double k = 1 - std::exp(-2 * M_PI * 6000 / kRate);
    double a = 0, b = 0, phase = 0;
    for (size_t i = 0; i < x.size(); i++) {
        const double t = (double)i / kRate;
        a += k * (gauss(rng) - a);
        b += k * (a - b);
        const double dev = (music ? 320000 * b : 50000 * std::sin(2 * M_PI * 1000 * t)) + 6750 * std::sin(2 * M_PI * 19000 * t);
        phase = std::remainder(phase + 2 * M_PI * dev / kRate, 2 * M_PI);
        x[i] = cf32((float)std::cos(phase), (float)std::sin(phase));
    }
    return x;
}

static double costNs(const std::vector<cf32>& x) {
    HdrReceiver rx;
    rx.setSilent(true);
    rx.configure(kRate);
    const double t0 = processCpuSecs();
    for (size_t i = 0; i < x.size(); i += 40000) rx.feed(&x[i], std::min<size_t>(40000, x.size() - i));
    return (processCpuSecs() - t0) * 1e9 / (double)x.size();
}

int main() {
    const double chain = chainNs();
    std::vector<cf32> x((size_t)(6 * kRate), cf32(0, 0));
    addNoise(x, 0.1f);
    const double noise = costNs(x) / chain;
    x = station(true, 6);
    addNoise(x, 0.02f);
    const double music = costNs(x) / chain;
    x = station(false, 6);
    addNoise(x, 0.02f);
    const double tone = costNs(x) / chain;
    printf("  one product %.2f ns; a sample costs %.1f products on noise, %.1f on an FM station with music, %.1f with a tone\n", chain, noise, music, tone);

    // a station that comes on after 3 s of noise, at ten places in its symbols
    double mean = 0, worst = 0;
    for (int run = 0; run < 10; run++) {
        SynthConfig sc;
        sc.mode = 23; sc.snrDb = 15;
        auto syn = makeHdrSynth(sc, kRate);
        std::vector<cf32> s((size_t)(1.5 * kRate));
        syn->generate(s.data(), (size_t)(1 + run * 137000));
        syn->generate(s.data(), s.size());
        x.assign((size_t)((3 + run * 0.07) * kRate), cf32(0, 0));
        addNoise(x, 0.05f);
        const double start = (double)x.size() / kRate;
        x.insert(x.end(), s.begin(), s.end());
        HdrReceiver rx;
        rx.setSilent(true);
        rx.configure(kRate);
        HdrTelemetry t;
        double at = 99;
        for (size_t i = 0; i < x.size() && at > 98; i += 40000) {
            rx.feed(&x[i], std::min<size_t>(40000, x.size() - i));
            if (rx.telemetry(t, 0) && t.band == 1 && t.state >= 2) at = (double)(i + 40000) / kRate - start;
        }
        mean += at / 10;
        worst = std::max(worst, at);
    }
    printf("  a station after noise is found after %.3f s in the mean, %.3f s at worst\n", mean, worst);
    // the search as it was took 0.31 s in the mean and 0.43 s at worst; a look that let it rest took 0.43 and 0.65
    CHECK(mean < 0.40 && worst < 0.55, "a station after noise took %.3f s in the mean, %.3f s at worst", mean, worst);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    // 54 products on noise and 53 with a tone with the sideband filters of the search run sample by sample, about 30 over FFT blocks
    CHECK(noise < 42 * room, "a sample of noise costs %.1f products", noise);
    CHECK(music < 42 * room, "a sample of an FM station without HD costs %.1f products", music);
    CHECK(tone < 42 * room, "a sample of an FM station with a tone costs %.1f products", tone);
    return testSummary("hdr cost");
}
