// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GK-2A CDAS and GOES SD rest while there is only noise, and a signal that begins later is received from its start. Simulated only.
#include "dect2/sd3/sd3_gen.h"
#include "dect2/sd3/sd3_rx.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

constexpr size_t kBlock = 1 << 14;
constexpr double kPi = 3.14159265358979323846;

struct Bench {
    int p;
    double rate;
    Sd3Receiver rx;
    std::vector<cf32> pool, b;
    std::mt19937 rng{5};
    int64_t at = 0;
    explicit Bench(int profile) : p(profile), rate(sd3Profile(profile).sampleRate), rx(profile), pool((size_t)1 << 21), b(kBlock) {
        std::normal_distribution<float> nd(0.f, 1.f);
        for (auto& v : pool) v = cf32(nd(rng), nd(rng));
        rx.configure(rate);
    }
    // the noise of the generator at this Es/N0, a dimension
    double sigma(double snr) const { return 0.4 * std::sqrt(rate / sd3LinkAt(p, 0).sym / 2 / std::pow(10.0, snr / 10)); }
    // slope: a first-order filter's (0.17: 3 dB from end to end); tone: a steady carrier's amplitude
    void noise(double sec, double sg, double slope = 0, double tone = 0) {
        cf32 y(0, 0);
        for (double done = 0; done < sec * rate; done += (double)kBlock) {
            const cf32* s = &pool[rng() % (pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++, at++) {
                y = (float)slope * y * cf32(0.6f, 0.8f) + (float)sg * s[i];
                b[i] = y;
                if (tone > 0) b[i] += std::polar((float)tone, (float)(2 * kPi * (double)(at % 32) / 32));
            }
            rx.feed(b.data(), kBlock);
        }
    }
    void signal(Sd3Generator& g, double sec) { for (double done = 0; done < sec * rate; done += (double)kBlock) { g.generate(b.data(), kBlock); rx.feed(b.data(), kBlock); } }
    Sd3GenConfig gen(double snr, double cfo) const {
        Sd3GenConfig g; g.profile = p; g.rate = rate; g.snrDb = snr; g.cfoHz = cfo; g.clockPpm = 10; g.seed = 3; g.phaseDeg = 50;
        return g;
    }
    Sd3Telemetry now() { rx.flush(); Sd3Telemetry t; rx.telemetry(t, 0); return t; }
};

int main() {
    for (int p : {(int)kSd3Cdas, (int)kSd3GoesSd}) {
        const char* id = sd3Profile(p).id;
        const double weak = p == kSd3Cdas ? 10 : 0;
        const uint64_t want = p == kSd3Cdas ? 114 : 1040;   // of 122 and 1092 in 0.2 s: the loops may take a few frames

        // noise, also with a slope and with a steady carrier, does not reach the demodulator
        const struct { double slope, tone; } kinds[] = {{0, 0}, {0.17, 0}, {0, 0.2}, {0, 0.01}};
        for (auto& k : kinds) {
            Bench n(p);
            n.noise(2, 0.2, k.slope, k.tone);
            const Sd3Telemetry t = n.now();
            const double used = (double)n.rx.demodulated() / (2 * n.rate);
            printf("  %-9s noise, slope %.2f, carrier %.2f: %.1f %% demodulated, state %d\n", id, k.slope, k.tone, 100 * used, t.state);
            CHECK(used < 0.05 && t.state == 0 && t.blocksOk == 0, "%s: %.0f %% of the noise demodulated, %llu frames", id, 100 * used, (unsigned long long)t.blocksOk);
        }

        // a weak signal after noise, on frequency and far off it, comes from its first frame on
        for (double start : {1.05, 3.3}) for (double cfo : {0.0, 890000.0}) {
            Bench r(p);
            r.noise(start, r.sigma(weak));
            Sd3Generator g(r.gen(weak, cfo));
            r.signal(g, 0.2);
            const Sd3Telemetry t = r.now();
            printf("  %-9s %.0f dB %+.0f kHz after %.2f s: %llu frames, offset %.0f Hz\n", id, weak, cfo / 1e3, start, (unsigned long long)t.blocksOk, t.cfoHz);
            CHECK(t.blocksOk >= want, "%s: %llu frames after the noise", id, (unsigned long long)t.blocksOk);
            // the signal ends: rest again after a second; reset() leaves nothing of it, a signal at another offset is found
            const uint64_t d0 = r.rx.demodulated();
            r.noise(3, r.sigma(weak));
            CHECK((double)(r.rx.demodulated() - d0) < 1.2 * r.rate, "%s: still demodulating noise after the signal", id);
            r.rx.reset();
            r.noise(0.3, r.sigma(weak));
            CHECK(r.rx.demodulated() == 0 && r.now().state == 0, "%s: awake after reset()", id);
            Sd3Generator h(r.gen(weak, -300000));
            r.signal(h, 0.2);
            const Sd3Telemetry u = r.now();
            CHECK(u.blocksOk >= want && std::fabs(u.cfoHz + 300000) < 500, "%s: %llu frames after reset(), offset %.0f", id, (unsigned long long)u.blocksOk, u.cfoHz);
        }
    }

    // GOES SD near its threshold gives no frames for seconds, but its carrier line is there: the demodulator keeps running, however the signal
    // begins, and rests once the line is gone. The frames themselves come by chance here, so the samples demodulated are counted.
    for (double lead : {0.0, 2.0}) for (double snr : {-3.5, -4.5}) {
        Bench r(kSd3GoesSd);
        const double sg = r.sigma(snr);
        r.noise(lead, sg);
        Sd3Generator g(r.gen(snr, 30000));
        const uint64_t d0 = r.rx.demodulated();
        r.signal(g, 5);
        const uint64_t d1 = r.rx.demodulated();
        r.noise(4, sg);
        const double used = (double)(d1 - d0) / (5 * r.rate), after = (double)(r.rx.demodulated() - d1) / r.rate;
        printf("  goessd %.1f dB after %.0f s: %.0f %% demodulated, %.2f s of the noise after it, %llu frames\n", snr, lead, 100 * used, after, (unsigned long long)r.now().blocksOk);
        CHECK(used > 0.98, "weak signal at %.1f dB: only %.0f %% demodulated", snr, 100 * used);
        CHECK(after < 1.5, "%.2f s of noise demodulated after the weak signal", after);
    }

    // a signal that gave frames, then fades so far that it gives none: not taken for a foreign one when it is strong again
    {
        Bench r(kSd3GoesSd);
        Sd3Generator g(r.gen(0, 30000)), w(r.gen(-5, 30000));
        r.signal(g, 0.5);
        const uint64_t d0 = r.rx.demodulated();
        r.signal(w, 3);
        const double used = (double)(r.rx.demodulated() - d0) / (3 * r.rate);
        const uint64_t was = r.now().blocksOk;
        Sd3Generator h(r.gen(0, 30000));
        r.signal(h, 0.2);
        const uint64_t more = r.now().blocksOk - was;
        printf("  goessd faded for 3 s: %.0f %% demodulated, then %llu frames in 0.2 s\n", 100 * used, (unsigned long long)more);
        CHECK(used > 0.98 && more > 800, "after a fade: %.0f %% demodulated, %llu frames", 100 * used, (unsigned long long)more);
    }

    // another signal in the channel: its line wakes the demodulator, but not all the time
    {
        Bench r(kSd3Cdas);
        Sd3GenConfig c; c.profile = kSd3Mdl; c.rate = r.rate; c.snrDb = 15;
        Sd3Generator g(c);
        r.signal(g, 6);
        const double used = (double)r.rx.demodulated() / (6 * r.rate);
        printf("  another signal: %.0f %% demodulated\n", 100 * used);
        CHECK(used > 0.05 && used < 0.6, "another signal: %.0f %% demodulated", 100 * used);
    }

    // a signal that rises 1 dB every 0.1 s out of the noise, from 9 dB below the first frame: found when it is strong enough, not seconds later
    {
        Bench r(kSd3Cdas);
        Sd3Generator g(r.gen(99, 50000));
        std::vector<cf32> s(kBlock);
        const float sg = (float)r.sigma(0);
        double t = 0, first = -1;
        for (; t < 2.6 && first < 0; t += (double)kBlock / r.rate) {
            const float a = (float)std::pow(10.0, t * 10 / 20);
            g.generate(s.data(), kBlock);
            const cf32* n = &r.pool[r.rng() % (r.pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++) r.b[i] = a * s[i] + sg * n[i];
            r.rx.feed(r.b.data(), kBlock);
            if (r.now().blocksOk) first = t;
        }
        printf("  rising signal: the first frame at %.2f s, %.1f dB\n", first, 10 * first);
        CHECK(first > 0 && first < 1.3, "rising signal: first frame at %.2f s", first);
    }
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
