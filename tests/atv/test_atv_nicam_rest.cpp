// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The NICAM search on a channel without NICAM: short looks only (counted in samples demodulated, not timed), and NICAM that begins or comes
// back in the middle of a programme is still found within two seconds.
#include "dect2/atv/atv_sound2.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static constexpr double kRate = 10e6, kCarrier = 3.8e6;
static constexpr size_t kChunk = 20000;    // 2 ms

struct Air {
    std::vector<cf32> noise;
    std::mt19937 pick{3};
    NicamTx tx;
    NicamRx rx;
    double t = 0, other = 0;               // other: peak of an FM carrier 108 kHz below (where A2 has its second one), 0 none
    double phase = 0;
    std::vector<cf32> buf;
    std::vector<float> l, r;
    static NicamTxConfig cfg() { NicamTxConfig c; c.rate = kRate; c.level = 0.04; return c; }
    explicit Air(double snrDb) : noise(1 << 20), tx(cfg()) {
        std::mt19937 g(1);
        std::normal_distribution<float> d(0.f, (float)(std::sqrt(0.0016 * (kRate / 364e3) / std::pow(10.0, snrDb / 10)) / std::sqrt(2.0)));
        for (auto& v : noise) v = cf32(d(g), d(g));
        rx.configure(kRate);
    }
    void run(double seconds, bool nicamOn) {
        for (long i = std::lround(seconds * kRate / kChunk); i > 0; i--) {
            const size_t at = pick() % (noise.size() - kChunk);
            buf.assign(noise.begin() + (long)at, noise.begin() + (long)(at + kChunk));
            if (nicamOn) tx.add(buf.data(), kChunk, kCarrier);
            if (other > 0)
                for (auto& v : buf) {
                    phase += 2 * M_PI * (kCarrier - 108e3 + 40e3 * std::sin(2 * M_PI * 1000 * t)) / kRate;
                    t += 1 / kRate;
                    v += (float)other * cf32((float)std::cos(phase), (float)std::sin(phase));
                }
            l.clear(); r.clear();
            rx.process(buf.data(), kChunk, kCarrier, false, 0, l, r);
        }
    }
    // seconds of NICAM until its sound is there, 5 when it never is
    double find() {
        for (int i = 1; i <= 500; i++) { run(0.01, true); if (rx.audioValid()) return i * 0.01; }
        return 5;
    }
};

// no NICAM: nothing but noise, or another carrier close by (a clean constant-envelope one must not pass for NICAM)
static void absent(const char* name, double other) {
    Air a(14);
    a.other = other;
    a.run(6.0, false);
    const double share = (double)a.rx.status().worked / (6.0 * kRate);
    printf("no NICAM, %-20s demodulated %.0f %% of the input\n", name, 100 * share);
    CHECK(!a.rx.status().locked, "%s: locked without NICAM", name);
    CHECK(share < 0.30, "%s: the search does not rest (%.0f %%)", name, 100 * share);
}

int main() {
    absent("noise", 0);
    absent("an FM carrier", 0.1);
    // begins in the middle of a programme, at different places in the pause, good and weak; then it goes for long and comes back
    const struct { double snr, at, gap; } k[] = {{20, 1.9, 5.0}, {20, 2.25, 0.5}, {20, 2.6, 4.3}, {12, 2.45, 4.7}};
    for (const auto& c : k) {
        Air a(c.snr);
        a.run(c.at, false);
        const double first = a.find();
        a.run(1.0, true);
        CHECK(a.rx.audioValid(), "%g dB: the sound does not stay", c.snr);
        a.run(c.gap, false);
        const double again = a.find();
        printf("NICAM at %g dB beginning at %.2f s: found after %.2f s; back after %.1f s without: found after %.2f s\n", c.snr, c.at, first, c.gap, again);
        CHECK(first < 2.0, "%g dB at %.2f s: found after %.2f s", c.snr, c.at, first);
        CHECK(again < 2.0, "%g dB, %.1f s gap: found again after %.2f s", c.snr, c.gap, again);
    }
    printf("%s\n", fails ? "FAILED" : "OK");
    return fails ? 1 : 0;
}
