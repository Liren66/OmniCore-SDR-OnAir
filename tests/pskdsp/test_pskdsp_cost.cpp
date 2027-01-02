// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The search of the PSK demodulator must stay cheap on noise: every stretch of the samples is transformed once, and the exact analysis runs
// only when that shows something. Measured against a chain of products that each wait for the one before, timed in the same program, so the
// processor does not matter. The cheap look must not say no to what the exact measurement finds, and the caller's block sizes change nothing.
#include "dect2/common/stable_random.h"
#include "dect2/pskdsp/pskdsp.h"
#include "dect2/pskdsp/pskdsp_rx.h"
#include "dect2/pskdsp/pskdsp_tel.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;

constexpr double kRate = 2e6, kLeast = 0.4;   // s of processor time in each measurement
// products an input sample
#ifdef __APPLE__
constexpr double kMostNoise = 14;   // measured: 6.9; with an exact analysis at every look 60
#else
constexpr double kMostNoise = 80;   // the other compilers need two to five times more of the same chain
#endif

static double product() {   // seconds for one
    volatile float seed = 1.0000001f;
    const float m = seed;
    float v = 1;
    double n = 0, t = 0;
    const double t0 = threadCpuSecs();
    while (t < kLeast) {
        for (int k = 0; k < 1000000; k++) v = v * m + 1e-9f;
        if (v > 1e6f) v = 1;
        n += 1e6;
        t = threadCpuSecs() - t0;
    }
    seed = v;
    return t / n;
}

static std::vector<cf32> noiseOf(size_t n, float sigma, uint32_t seed) {
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> nd(0.f, sigma);
    std::vector<cf32> v(n);
    for (auto& x : v) { const float a = nd(rng), b = nd(rng); x = cf32(a, b); }
    return v;
}

int main() {
    {   // the cost on noise
        const std::vector<cf32> x = noiseOf((size_t)(2 * kRate), 0.1f, 3);
        PskdReceiver rx;
        rx.configure(kRate); rx.setSignalOffset(-250e3);
        const auto feed = [&] { for (size_t i = 0; i < x.size(); i += 8192) rx.feed(&x[i], std::min<size_t>(8192, x.size() - i)); };
        feed();
        double best = 1e9;
        for (int k = 0; k < 3; k++) {   // the best of three: other programs run too
            const double one = product();
            double t = 0, n = 0;
            while (t < kLeast) { const double t0 = threadCpuSecs(); feed(); t += threadCpuSecs() - t0; n += (double)x.size(); }
            best = std::min(best, t / n / one);
        }
        PskdTelemetry t;
        rx.telemetry(t, 0);
        printf("noise: %.2f products a sample, %llu looks, state %d\n", best, (unsigned long long)t.analyses, t.state);
        CHECK(t.state == 0 && !t.signal, "noise taken for a signal");
        CHECK(t.analyses >= 10, "%llu looks", (unsigned long long)t.analyses);
        CHECK(cpuClockCoarse() || best < kMostNoise, "%.2f products a sample", best);
    }
    {   // the look against the exact measurement: weak signals, whole and in short pieces, at any place in the span
        const double fs = 60000;
        const size_t window = (size_t)(2 * fs);
        int found = 0, missed = 0, quiet = 0, quietYes = 0;
        for (uint32_t seed = 1; seed <= 240; seed++) {
            std::mt19937 rng(seed);
            std::vector<cf32> x = noiseOf((size_t)(3.5 * fs), 0.1f, seed + 1000);
            if (seed % 6) {
                pskd::GenSpec g;
                g.order = seed % 2 ? pskd::Order::Bpsk : pskd::Order::Qpsk;
                g.baud = seed % 3 ? 600 : 6000; g.fs = fs; g.esn0Db = 300; g.payloadBits = 960; g.seed = seed;
                g.frames = seed % 3 ? 2 : 12;
                g.offsetHz = ((double)(rng() % 1000) / 1000 - 0.5) * 16000;
                const std::vector<pskd::cf> s = pskd::generate(g);
                double p = 0;
                for (const auto& v : s) p += std::norm(v);
                p /= (double)s.size();
                const double es = 3 + (double)(seed % 8);
                const float a = (float)std::sqrt(0.02 * std::pow(10.0, es / 10) * g.baud / fs / p);
                const size_t at = rng() % x.size(), len = seed % 4 ? s.size() : s.size() / 4;
                for (size_t i = 0; i < len && at + i < x.size(); i++) x[at + i] += s[i] * a;
            }
            pskd::SpanLook look;
            look.configure(fs, window, 20000);
            for (double t = 0.5; t <= 3.5; t += 0.5) {
                const size_t n = (size_t)(t * fs), have = std::min(n, window);
                const bool exact = pskd::findCarrier(&x[n - have], have, fs, true, 0, 10000, 20000).found, maybe = look.maybe(&x[n - have], have, n, 10000);
                if (exact) { found++; missed += !maybe; }
                if (seed % 6 == 0 && n >= window) { quiet++; quietYes += maybe; }
            }
            const uint64_t most = (uint64_t)(3.5 * fs / 2048);   // 4096 samples each, half overlapped
            CHECK(look.transforms() <= most, "%llu transforms, %llu are enough for all of the samples", (unsigned long long)look.transforms(), (unsigned long long)most);
        }
        printf("look: %d found by the exact measurement, %d of them missed; noise %d, let through %d\n", found, missed, quiet, quietYes);
        CHECK(found > 300 && missed == 0, "%d of %d missed", missed, found);
        CHECK(quietYes == 0, "%d of %d looks at noise let through", quietYes, quiet);
    }
    {   // a signal after noise, in any blocks: found at the same sample, with the same bits
        SynthConfig c;
        c.snrDb = 12; c.cfoHz = 1500; c.modeVal[0] = 9600;
        std::vector<cf32> x((size_t)(4.5 * kRate));
        makePskdSynth(c, kRate)->generate(x.data(), x.size());
        const std::vector<cf32> quiet = noiseOf((size_t)(2.7 * kRate), 0.3f, 8);
        std::copy(quiet.begin(), quiet.end(), x.begin());
        PskdTelemetry t[3];
        for (int k = 0; k < 3; k++) {
            PskdReceiver rx;
            rx.configure(kRate); rx.setSignalOffset(-250e3);
            PskdSettings s; s.sync = "1ACFFC1D";
            rx.setSettings(s);
            std::mt19937 rng(4);
            for (size_t i = 0; i < x.size();) { const size_t n = std::min<size_t>(x.size() - i, k == 0 ? 8192 : k == 1 ? 1 + rng() % 9000 : x.size()); rx.feed(&x[i], n); i += n; }
            rx.telemetry(t[k], 0);
            printf("blocks %d: state %d, %.2f Bd, %llu bits, %llu syncs\n", k, t[k].state, t[k].baud, (unsigned long long)t[k].bitsTotal, (unsigned long long)t[k].syncs);
            CHECK(t[k].state == 2 && t[k].syncs >= 10, "state %d, %llu syncs", t[k].state, (unsigned long long)t[k].syncs);
            CHECK(t[k].bitsTotal == t[0].bitsTotal && t[k].bits == t[0].bits && t[k].syncAt == t[0].syncAt && t[k].analyses == t[0].analyses, "blocks %d change the result", k);
        }
    }
    return testSummary("pskdsp_cost");
}
