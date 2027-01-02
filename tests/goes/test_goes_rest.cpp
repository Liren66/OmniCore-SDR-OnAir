// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The xRIT receiver (GOES HRIT, GK-2A HRIT and LRIT, Elektro-L HRIT) rests on noise: plain noise, noise with a slope and steady carriers do not
// reach the demodulator, and a weak signal that begins after noise, also far off the dial, is received from its start on. Long runs about the
// threshold, bursts of a second, damaged samples and the end of a recording.
#include "dect2/goes/goes_gen.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_tel.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

// threshold: Es/N0 (dB) from which nearly every frame decodes; off: a carrier offset; sec, longSec: length of the short and of the long runs
struct Link { const char* name; double rate, sym; bool qpsk, oqpsk; double threshold, off, sec, longSec; };

struct Bench {
    static constexpr size_t kBlock = 30000;
    const Link& l;
    double snr;
    GoesReceiver rx;
    std::mt19937 rng;
    std::vector<cf32> pool, b;
    int64_t at = 0;
    double first = -1;                                   // when the first frame came
    std::vector<cf32> damage;                            // put into every block
    Bench(const Link& link, double snrDb, unsigned seed = 11) : l(link), snr(snrDb), rng(seed), pool((size_t)1 << 20), b(kBlock) {
        dect2::normal_distribution<float> nd(0.f, 1.f);
        for (auto& v : pool) v = cf32(nd(rng), nd(rng));
        rx.setSymbolRate(l.sym);
        if (l.oqpsk) rx.setOqpsk(true); else rx.setQpsk(l.qpsk);
        rx.setCaduCallback([this](const uint8_t*) { if (first < 0) first = (double)at / l.rate; });
        rx.configure(l.rate);
    }
    GoesGenConfig signal(double off) const {
        GoesGenConfig g;
        g.rate = l.rate; g.symbolRate = l.sym; g.snrDb = 100; g.cfoHz = off; g.sroPpm = 10; g.qpsk = l.qpsk; g.oqpsk = l.oqpsk; g.fillFrames = 4; g.seed = 3;
        return g;
    }
    // the frames begin somewhere else with every start, and so does the symbol clock
    void skip(GoesGenerator& gen) {
        std::vector<cf32> s(1 + rng() % (size_t)(2 * 16384 * l.rate / (l.sym * (l.qpsk ? 2 : 1))));
        gen.generate(s.data(), s.size());
    }
    uint64_t sent(double sec) const { return (uint64_t)(sec * l.sym * (l.qpsk ? 2 : 1) / 16384); }
    // the noise beside a signal of the generator's level (0.2); slope: a first-order filter's; tone: a steady carrier's amplitude
    void run(double sec, GoesGenerator* gen, double slope = 0, double tone = 0) {
        const float sg = (float)(0.2 * std::sqrt(l.rate / l.sym / 2 / std::pow(10.0, snr / 10)));
        cf32 last(0, 0);
        for (int64_t end = at + (int64_t)(sec * l.rate); at < end; at += (int64_t)kBlock) {
            if (gen) gen->generate(b.data(), kBlock); else std::fill(b.begin(), b.end(), cf32(0, 0));
            const cf32* s = &pool[rng() % (pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++) {
                b[i] += sg * (s[i] + (float)slope * last * cf32(0, 1));
                last = s[i];
                if (tone > 0) b[i] += std::polar((float)tone, (float)(2 * 3.14159265358979 * (double)((at + (int64_t)i) % 96) / 96));
            }
            for (size_t i = 0; i < damage.size(); i++) b[1000 + 7000 * i] = damage[i];
            rx.feed(b.data(), kBlock);
        }
    }
    GoesTelemetry now() { GoesTelemetry t; rx.telemetry(t, 0); return t; }
};

static void noise(const Link& l) {
    const struct { double slope, tone; } kinds[] = {{0, 0}, {0.35, 0}, {0, 0.2}, {0, 0.02}};
    for (const auto& k : kinds) {
        Bench n(l, l.threshold);
        n.run(1, nullptr, k.slope, k.tone);
        const GoesTelemetry t = n.now();
        const double used = (double)n.rx.demodulated() / l.rate;
        printf("  %-14s noise, slope %.2f, carrier %.2f: %.1f %% demodulated, state %d\n", l.name, k.slope, k.tone, 100 * used, t.state);
        CHECK(used < 0.1 && t.state == 0 && t.blocksOk == 0, "%s: %.0f %% of the noise demodulated, state %d", l.name, 100 * used, t.state);
    }
}

// One start says little: 1 dB above the threshold the worst links miss 3 frames on average, single starts up to 16 (80 starts, every version).
// So the mean of 16 starts counts.
static void starts(const Link& l) {
    const int n = 16;
    for (double start : {0.0, 1.05}) for (double off : {0.0, l.off}) {
        double missed = 0, most = 0;
        for (int i = 0; i < n; i++) {
            Bench r(l, l.threshold + 1, (unsigned)(101 + i));
            r.run(start, nullptr);
            GoesGenerator gen(r.signal(off));
            r.skip(gen);
            r.run(l.sec, &gen);
            r.run(0.3, nullptr);   // the last reports
            const double m = (double)r.sent(l.sec) - (double)r.now().blocksOk;
            missed += m / n; most = std::max(most, m);
        }
        printf("  %-14s Es/N0 %.1f dB from %.2f s, %+.0f kHz: %.1f of %llu frames missed, at most %.0f\n", l.name, l.threshold + 1, start, off / 1e3, missed, (unsigned long long)Bench(l, 0).sent(l.sec), most);
        CHECK(missed <= 6, "%s from %.2f s, %+.0f kHz: %.1f frames missed", l.name, start, off / 1e3, missed);
    }
    // the first two whole frames of a clear signal are enough to find where the frames start
    const double frame = 16384 / (l.sym * (l.qpsk ? 2 : 1));
    std::vector<double> after;
    for (int i = 0; i <= n; i++) {
        Bench r(l, 8, (unsigned)(201 + i));
        r.run(0.5, nullptr);
        const double from = (double)r.at / l.rate;
        GoesGenerator gen(r.signal(0));
        r.skip(gen);
        r.run(4 * frame + 0.3, &gen);
        after.push_back(r.first > 0 ? r.first - from : 99);
    }
    std::sort(after.begin(), after.end());
    printf("  %-14s first frame after %.3f s (at most %.3f)\n", l.name, after[n / 2], after.back());
    CHECK(after[n / 2] < 3 * frame + 0.1 && after.back() < 5 * frame + 0.2, "%s: first frame after %.3f s, at most %.3f", l.name, after[n / 2], after.back());
}

static void threshold(const Link& l) {
    const struct { double above, least; } levels[] = {{-1, 0}, {-0.5, 0}, {0, 0.7}, {0.5, 0.9}};
    for (const auto& v : levels) {
        Bench r(l, l.threshold + v.above);
        r.run(0.3, nullptr);
        GoesGenerator gen(r.signal(0));
        r.run(l.longSec, &gen);
        const GoesTelemetry t = r.now();
        const double part = (double)t.blocksOk / (double)r.sent(l.longSec);
        printf("  %-14s %.0f s at Es/N0 %.2f dB: %.0f %% of the frames\n", l.name, l.longSec, r.snr, 100 * part);
        CHECK(part >= v.least && t.crcErrors == 0, "%s at Es/N0 %.2f dB: %.0f %% of the frames, %llu CRC errors", l.name, r.snr, 100 * part, (unsigned long long)t.crcErrors);
    }
}

static void bursts(const Link& l) {
    Bench r(l, l.threshold + 1);
    const int n = 2;
    for (int i = 0; i < n; i++) {
        r.run(0.6, nullptr);
        GoesGenerator gen(r.signal(0));
        r.run(1, &gen);
    }
    r.run(0.3, nullptr);
    const uint64_t ok = r.now().blocksOk, sent = n * r.sent(1);
    printf("  %-14s %d bursts of 1 s: %llu of %llu frames\n", l.name, n, (unsigned long long)ok, (unsigned long long)sent);
    CHECK((double)ok >= 0.8 * (double)sent - n, "%s, bursts: %llu of %llu frames", l.name, (unsigned long long)ok, (unsigned long long)sent);
}

static void damaged(const Link& l) {
    Bench r(l, l.threshold + 3);
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    r.damage = {cf32(nan, 0), cf32(0, inf), cf32(1e20f, -1e20f), cf32(-inf, nan)};
    r.run(1, nullptr);
    const double used = (double)r.rx.demodulated() / l.rate;
    GoesGenerator gen(r.signal(0));
    r.run(l.sec, &gen);
    r.run(0.3, nullptr);
    const GoesTelemetry t = r.now();
    const uint64_t sent = r.sent(l.sec);
    printf("  %-14s damaged samples: %.1f %% of the noise demodulated, %llu of %llu frames, level %.1f dB\n", l.name, 100 * used, (unsigned long long)t.blocksOk, (unsigned long long)sent, t.levelDb);
    CHECK(used < 0.1 && t.blocksOk + 5 >= sent && std::isfinite(t.levelDb), "%s, damaged samples: %.0f %%, %llu of %llu frames, level %.1f", l.name, 100 * used, (unsigned long long)t.blocksOk, (unsigned long long)sent, t.levelDb);
}

// a signal that begins just before a recording ends, wherever the last look was; the engine sends some silence before flush()
static void recordingEnds(const Link& l) {
    for (double start : {1.0, 1.012, 1.024, 1.036}) {
        Bench r(l, 10);
        r.run(start, nullptr);
        GoesGenerator gen(r.signal(0));
        r.run(0.03, &gen);
        const std::vector<cf32> silence(65536);
        r.rx.feed(silence.data(), silence.size());
        r.rx.flush();
        const uint64_t ok = r.now().blocksOk, sent = r.sent(0.03);
        printf("  %-14s the last 30 ms of a recording, from %.3f s: %llu of %llu frames\n", l.name, start, (unsigned long long)ok, (unsigned long long)sent);
        CHECK(ok + 4 >= sent, "%s, end of a recording, from %.3f s: %llu of %llu frames", l.name, start, (unsigned long long)ok, (unsigned long long)sent);
    }
}

// a signal further off the dial than its line can tell (it repeats every rate / 2 of offset, QPSK rate / 4), in a capture not much wider than it
static void offTheDial() {
    const struct { Link l; double snr; } cases[] = {
        {{"GOES HRIT", 2.4e6, 927e3, false, false, -1.5, 610e3, 0.6, 0}, 8},
        {{"GOES HRIT", 2.4e6, 927e3, false, false, -1.5, -560e3, 0.6, 0}, 0},
        {{"GK-2A HRIT", 8e6, 3e6, true, false, 2, 1100e3, 0.2, 0}, 4},
        {{"Elektro OQPSK", 2.5e6, 1.15e6, true, true, 2.5, 350e3, 0.4, 0}, 5},
        {{"Elektro OQPSK", 3.2e6, 1.15e6, true, true, 2.5, -430e3, 0.4, 0}, 5},
    };
    for (const auto& c : cases) {
        Bench r(c.l, c.snr);
        r.run(0.2, nullptr);
        GoesGenerator gen(r.signal(c.l.off));
        r.run(c.l.sec, &gen);
        r.run(0.2, nullptr);
        const GoesTelemetry t = r.now();
        const uint64_t sent = r.sent(c.l.sec);
        printf("  %-14s %.1f Msps, Es/N0 %.1f dB, %+.0f kHz: %llu of %llu frames\n", c.l.name, c.l.rate / 1e6, c.snr, c.l.off / 1e3, (unsigned long long)t.blocksOk, (unsigned long long)sent);
        CHECK(t.blocksOk + 6 >= sent, "%s at %.1f Msps, %+.0f kHz: %llu of %llu frames", c.l.name, c.l.rate / 1e6, c.l.off / 1e3, (unsigned long long)t.blocksOk, (unsigned long long)sent);
    }
}

int main() {
    const Link links[] = {
        {"GOES HRIT", 2.4e6, 927e3, false, false, -1.5, 150e3, 0.8, 12},
        {"GK-2A HRIT", 10e6, 3e6, true, false, 2, 250e3, 0.3, 1.2},    // 370 frames a second: a short run is enough
        {"GK-2A LRIT", 2.4e6, 128e3, false, false, -1.5, 400e3, 2.5, 12},
        {"Elektro-L HRIT", 2.4e6, 665.4e3, false, false, -1.5, 120e3, 0.8, 12},
        {"Elektro OQPSK", 4e6, 1.15e6, true, true, 2.5, 150e3, 0.6, 5},
    };
    for (const Link& l : links) { noise(l); starts(l); threshold(l); bursts(l); damaged(l); }
    recordingEnds(links[1]);
    offTheDial();
    return testSummary("goes_rest");
}
