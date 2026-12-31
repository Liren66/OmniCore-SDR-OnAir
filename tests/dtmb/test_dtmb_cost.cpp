// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the DTMB receiver costs on noise alone (8 MHz channel, 10 Msps), against a chain of dependent products timed in the same program: the ratio
// says little about the machine and much about the code. And what the look in front of the frame search (dtmb_look.h) lets through: little of
// noise, of noise with a gap or with a carrier (the products of a carrier with the noise before and after it are not independent for PN595, so that
// a quarter of those looks passes: the search rests three quarters of the time), and every header 8 dB under the noise, with an offset, an echo as strong as the signal, a
// carrier far above it. And two parts of the receiver at work, each against a plain way of doing the same in the same program: the input filter
// against one dot product after the other, the de-interleaver against itself when it is not at the start of a round of its branches.
#include "dect2/dtmb/dtmb_demod.h"
#include "dect2/dtmb/dtmb_front.h"
#include "dect2/dtmb/dtmb_ldpc.h"
#include "dect2/dtmb/dtmb_look.h"
#include "dect2/dtmb/dtmb_testkit.h"
#include "../../core/src/dtmb/dtmb_simd.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::dtmb;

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

static std::vector<cf32> noise(size_t n, uint32_t seed) {
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> g(0.f, 0.1f);
    std::vector<cf32> x(n);
    for (cf32& v : x) { const float a = g(rng); v = cf32(a, g(rng)); }
    return x;
}

static double idleNs(long& packets) {
    DtmbReceiver rx;
    rx.configure(10e6, 8);
    rx.setPacketCallback([&](const uint8_t*, size_t n, double) { packets += (long)n; });
    const std::vector<cf32> x = noise(30000000, 7);   // 3 s, none of it twice
    const double t0 = processCpuSecs();
    for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
    return (processCpuSecs() - t0) / (double)x.size() * 1e9;
}

// What the body equaliser takes for a carrier or symbol: dense channel estimates of 200 lags at both headers
template <class Equalizer>
static double equaliserNs() {
    const std::vector<cf32> r = noise(6000, 3), h = noise(400, 4);
    Taps a, b;
    a.pre = b.pre = 40; a.post = b.post = 160;
    a.v.assign(h.begin(), h.begin() + 200); b.v.assign(h.begin() + 200, h.end());
    a.noise = b.noise = 0.01f;
    const std::vector<int8_t> chips = pnChips(Header::Pn945);
    std::vector<cf32> out((size_t)kBody);
    std::vector<float> var((size_t)kBody);
    Equalizer eq;
    double best = 1e9;
    for (int run = 0; run < 5; run++) {
        const double t0 = processCpuSecs();
        for (int i = 0; i < 4000; i++) eq.run(&r[500], a, chips.data(), b, chips.data(), 945, 0.9, out.data(), var.data());
        best = std::min(best, processCpuSecs() - t0);
    }
    return best / (4000.0 * kBody) * 1e9;
}

// The least time of two jobs run in turn, a over b; each stretch is long enough for the clock it is read from
template <class A, class B>
static double timeRatio(int times, A a, B b) {
    const double stretch = cpuClockCoarse() ? 0.5 : 0;
    double best[2] = {1e9, 1e9};
    for (int run = 0; run < 7; run++)
        for (int k = 0; k < 2; k++) {
            const double t0 = processCpuSecs();
            double took = 0;
            int rounds = 0;
            do {
                for (int i = 0; i < times; i++) { if (k == 0) a(); else b(); }
                rounds++;
                took = processCpuSecs() - t0;
            } while (took < stretch);
            best[k] = std::min(best[k], took / rounds);
        }
    return best[0] / best[1];
}

static double filterRatio() {
    const std::vector<cf32> in = noise(20000, 5);
    std::vector<float> re(20100), im(20100), h(64, 0.01f);
    for (size_t i = 0; i < in.size(); i++) { re[i] = in[i].real(); im[i] = in[i].imag(); }
    SrrcResampler front;
    front.configure(10e6);
    const int taps = (2 * (int)std::ceil(20 * front.ratio()) + 7) & ~7;   // as the filter has them
    std::vector<cf32> out;
    volatile float sink = 0;
    return timeRatio(100, [&] { out.clear(); front.process(in.data(), in.size(), out); sink = out[5].real(); },
                     [&] {
                         const int n = (int)(20000 / front.ratio());
                         float sum = 0;
                         for (int k = 0; k < n; k++) {
                             float a, b;
                             const size_t at = (size_t)((double)k * front.ratio());
                             dotRI(&re[at], &im[at], h.data(), taps, a, b);
                             sum += a + b;
                         }
                         sink = sum;
                     });
}

static double interleaverRatio() {
    struct Cell { float a, b; };
    const size_t n = (size_t)kDataSymbols;   // whole rounds
    ConvInterleaver<Cell> even(720, true), odd(720, true);
    std::vector<Cell> in(n, Cell{1, 2}), out(n);
    odd.process(in.data(), out.data(), 1);
    return timeRatio(1000, [&] { even.process(in.data(), out.data(), n); }, [&] { odd.process(in.data(), out.data(), n); });
}

struct Share { int seen = 0, of = 0; };

// The looks that pass among `looks` stretches of noise; carrier: its power over the noise, 0 for none; every other stretch half zeros with gap
static Share onNoise(int looks, float carrier, bool gap) {
    const std::vector<cf32> n = noise((size_t)looks * HeaderLook::kLook, 11);
    std::vector<cf32> x((size_t)HeaderLook::kLook);
    HeaderLook look;
    Share r;
    const float a = std::sqrt(carrier * 0.02f);
    for (int t = 0; t < looks; t++) {
        for (int i = 0; i < HeaderLook::kLook; i++) {
            x[(size_t)i] = n[(size_t)t * HeaderLook::kLook + (size_t)i] + a * cf32((float)std::cos(0.7 * i), (float)std::sin(0.7 * i));
            if (gap && i > 9000 && i < 24000) x[(size_t)i] = cf32(0, 0);
        }
        r.of++;
        r.seen += look.seen(x.data());
    }
    return r;
}

static Share onSignal(Header h, int carriers, double snrDb, double cfoHz, bool echo, double toneDb) {
    SignalConfig sc = kit::makeSignal(h, Mapping::Qam4, Rate::R04, false, 10e6, snrDb);
    sc.tx.carriers = carriers;
    if (carriers == 1) sc.tx.phaseRotate = false;
    sc.cfoHz = cfoHz;
    if (echo) sc.echoes.push_back({0, 30});
    Signal s(sc, testPacketSource(1));
    SrrcResampler front;
    front.configure(10e6);
    HeaderLook look;
    Share r;
    std::vector<cf32> in(50000), y;
    const float a = toneDb > -90 ? sc.rms * (float)std::pow(10.0, toneDb / 20) : 0.f;
    double phase = 0;
    while (r.of < 12) {
        s.generate(in.data(), in.size());
        for (cf32& v : in) { v += a * cf32((float)std::cos(phase), (float)std::sin(phase)); phase = std::fmod(phase + 0.7, 6.283185307179586); }
        front.process(in.data(), in.size(), y);
        if (y.size() < (size_t)HeaderLook::kLook + 64) continue;
        r.of++;
        r.seen += look.seen(y.data() + 64);
        y.clear();
    }
    return r;
}

int main() {
    const Share quiet = onNoise(400, 0, false), tone = onNoise(200, 100, false), gap = onNoise(200, 0, true);
    printf("  looks that pass: noise %d of %d, with a carrier %d of %d, with a gap %d of %d\n", quiet.seen, quiet.of, tone.seen, tone.of, gap.seen, gap.of);
    CHECK(quiet.seen <= 40, "%d of %d looks at noise pass", quiet.seen, quiet.of);
    CHECK(tone.seen <= 80, "%d of %d looks at noise and a carrier pass", tone.seen, tone.of);
    CHECK(gap.seen <= 50, "%d of %d looks at noise with a gap pass", gap.seen, gap.of);
    for (int h = 0; h < 3; h++)
        for (int carriers : {3780, 1}) {
            if (carriers == 1 && (Header)h != Header::Pn595) continue;
            const Share weak = onSignal((Header)h, carriers, -8, 0, false, -99), off = onSignal((Header)h, carriers, 0, 40e3, false, -99);
            const Share echo = onSignal((Header)h, carriers, 3, 0, true, -99), beside = onSignal((Header)h, carriers, 20, 0, false, 0);
            printf("  %s C=%d: -8 dB %d, 40 kHz off %d, echo %d, carrier %d of 12\n", headerInfo((Header)h).name, carriers, weak.seen, off.seen, echo.seen, beside.seen);
            CHECK(weak.seen >= 11, "%s at -8 dB: %d of %d", headerInfo((Header)h).name, weak.seen, weak.of);
            CHECK(off.seen == off.of && echo.seen == echo.of && beside.seen == beside.of, "%s: offset %d, echo %d, carrier %d of 12", headerInfo((Header)h).name, off.seen, echo.seen, beside.seen);
        }
    const double chain = chainNs();
    long packets = 0;
    const double idle = idleNs(packets) / chain;
    printf("  one product %.2f ns; a sample of noise costs %.1f products\n", chain, idle);
    CHECK(packets == 0, "%ld packets out of noise", packets);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(idle < 5 * room, "a sample of noise costs %.1f products", idle);   // measured on a Mac: 2.4, and 12 before the look
    const double many = equaliserNs<BodyEqualizer>() / chain, one = equaliserNs<SingleCarrierEqualizer>() / chain;
    printf("  the equaliser costs %.1f products a carrier, %.1f a symbol of a single carrier\n", many, one);
    CHECK(many < 8 * room, "the equaliser costs %.1f products a carrier", many);
    CHECK(one < 8.5 * room, "the equaliser costs %.1f products a symbol of a single carrier", one);
    const double filter = filterRatio(), cells = interleaverRatio();
    printf("  of the plain way: filter %.2f, de-interleaver %.2f\n", filter, cells);
    CHECK(filter < 1.2 * room, "the input filter costs %.2f of single dot products", filter);   // measured on a Mac: 0.95, and 1.46 with two outputs at once
    CHECK(cells < 0.6, "whole rounds of the de-interleaver cost %.2f of cell by cell", cells);  // measured: 0.2 to 0.3, and 1 to 1.9 before
    return testSummary("dtmb cost");
}
