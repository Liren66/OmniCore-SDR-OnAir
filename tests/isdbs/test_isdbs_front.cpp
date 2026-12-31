// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The matched filter of the ISDB-S front end, calculated from its taps without any noise or luck: what it loses of the Es/N0 against a filter
// without end, alone and beside the next transponder (38.36 MHz away) 20 dB stronger. And what the front end costs while it follows a
// signal, against a chain of dependent products timed in the same program.
#include "../../core/src/isdbs/isdbs_front.h"
#include "dect2/dvbs/dvbs_gen.h"
#include "dect2/isdbs/isdbs.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <vector>
using namespace dect2;
using namespace dect2::isdbs;

static constexpr double kPi = 3.14159265358979323846;

// the raised cosine: the power spectrum of a transponder, f in symbol rates
static double spectrum(double f) {
    const double u = (std::fabs(f) - 0.5 * (1 - kRollOff)) / kRollOff;
    return u <= 0 ? 1 : u >= 1 ? 0 : 0.5 * (1 + std::cos(kPi * u));
}

// All as parts of the wanted symbol's power, the mean over the filter's phases: noise at Es/N0 = 0 dB, the other symbols, a neighbour as
// strong as the signal (the part of it under half the sample rate: the radio's own filter takes the rest)
struct Figures { double noise = 0, others = 0, neighbour = 0; };
static Figures figures(const Front::Matched& m) {
    Figures r;
    constexpr int kEvery = 16, kF = 2000;
    int rows = 0;
    for (int p = 0; p < m.phases; p += kEvery, rows++) {
        const float* h = m.taps + p * m.row;
        const auto at = [&](int i) { return (i - (m.count / 2 - 1) - (double)p / m.phases) / m.sps; };   // in symbols
        double power = 0, want = 0, others = 0, next = 0;
        for (int i = 0; i < m.count; i++) power += (double)h[i] * h[i];
        for (int k = -40; k <= 40; k++) {
            double g = 0;
            for (int i = 0; i < m.count; i++) g += h[i] * dvbs::rrcAt(at(i) - k, kRollOff);
            (k ? others : want) += g * g;
        }
        const double top = m.sps / 2, df = top / kF;
        for (int k = 0; k < kF; k++) {
            const double f = (k + 0.5) * df, s = spectrum(f - 38.36e6 / kSymbolRate);
            if (s == 0) continue;
            double re = 0, im = 0;
            for (int i = 0; i < m.count; i++) { re += h[i] * std::cos(2 * kPi * f * at(i)); im += h[i] * std::sin(2 * kPi * f * at(i)); }
            next += s * (re * re + im * im) * df;
        }
        r.noise += power * m.sps / want; r.others += others / want; r.neighbour += next / want;
    }
    r.noise /= rows; r.others /= rows; r.neighbour /= rows;
    return r;
}

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.3) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

int main() {
    const double n0 = std::pow(10, -0.68);   // Es/N0 6.8 dB, the edge of TC8PSK
    // dB allowed beside the neighbour: nothing in it is random, so each limit lies closely over the filter's figure (a plain taper of the same
    // length, which let 0.7 % of the blocks near the edge go at 48 Msample/s, is over every one of them)
    struct Rate { double fs, most; };
    for (const auto [fs, most] : {Rate{40e6, 0.002}, {48e6, 0.006}, {50e6, 0.0035}, {57.72e6, 0.007}, {61.44e6, 0.004}, {80e6, 0.008}, {96e6, 0.008}, {170e6, 0.0085}}) {
        Front front;
        front.configure(fs, 0);
        const Front::Matched m = front.matched();
        const Figures f = figures(m);
        const double alone = 10 * std::log10((f.noise * n0 + f.others) / n0), beside = 10 * std::log10((f.noise * n0 + f.others + 100 * f.neighbour) / n0);
        printf("  %6.2f Msample/s, %2d taps of %.2f a symbol: loses %.4f dB, beside a neighbour of +20 dB %.4f dB (it comes through at %.1f dB)\n",
               fs / 1e6, m.count, m.sps, alone, beside, 10 * std::log10(100 * f.neighbour + 1e-12));
        CHECK(alone < 0.005, "%.2f Msample/s: the filter loses %.4f dB", fs / 1e6, alone);
        CHECK(beside < most, "%.2f Msample/s: the filter loses %.4f dB beside a stronger neighbour", fs / 1e6, beside);
    }

    // tracking noise at 48 Msample/s, which costs the same as a signal
    std::vector<cf32> x(Front::kIn), out;
    uint32_t s = 1;
    const auto level = [&] { s = s * 1664525u + 1013904223u; return (float)(s >> 8) * 0x1p-24f - 0.5f; };
    for (cf32& v : x) v = cf32(level(), level());
    Front front;
    front.configure(48e6, 0);
    front.setTracking(true);
    double best = 1e30;
    for (int k = 0; k < 6; k++) {                    // the first round goes to the wide loops of the start
        const double t0 = threadCpuSecs();
        for (int i = 0; i < 500; i++) { out.clear(); front.process(x.data(), out); }
        if (k) best = std::min(best, (threadCpuSecs() - t0) * 1e9 / (500. * (double)Front::kIn));
    }
    const double chain = chainNs(), cost = best / chain;
    printf("  one product %.2f ns; following: a sample costs %.2f products\n", chain, cost);
#if defined(__APPLE__) && defined(__aarch64__)
    CHECK(cost < 3.0, "a sample costs %.2f products", cost);
#else
    CHECK(cost < 15.0, "a sample costs %.2f products", cost);
#endif
    return testSummary("isdbs front");
}
