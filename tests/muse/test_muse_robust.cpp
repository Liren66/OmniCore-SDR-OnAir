// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The MUSE receiver under real use: any block size, a late start, carriers, changes while it runs, broken samples.
#include "dect2/muse/muse_gen.h"
#include "dect2/muse/muse_rx.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>
#include "../common/test_util.h"
using namespace dect2;

struct Rx {
    MuseReceiver rx;
    MuseTelemetry t;
    std::vector<uint64_t> pictures;   // a hash of each
    std::vector<float> sound;
    uint64_t seen = 0;
    explicit Rx(double rate, double offset = 0) {
        rx.setSilent(true);
        rx.setAudioTap([this](const float* s, size_t n) { sound.insert(sound.end(), s, s + 2 * n); });
        rx.configure(rate);
        rx.setSignalOffset(offset);
    }
    void forget() { pictures.clear(); sound.clear(); }
    // Feeds it all; returns the ms after which the line sync was there (-1: never)
    double feed(const std::vector<cf32>& x, size_t block, double rate = 32e6) {
        double lock = -1;
        for (size_t i = 0; i < x.size(); i += block) {
            const size_t n = std::min(block, x.size() - i);
            rx.feed(x.data() + i, n);
            rx.telemetry(t, 0);
            if (lock < 0 && t.state > 0) lock = 1000.0 * (double)(i + n) / rate;
            if (auto f = rx.frame(seen)) {
                uint64_t h = 1469598103934665603u;
                for (uint8_t b : f->rgba) h = (h ^ b) * 1099511628211u;
                pictures.push_back(h);
            }
        }
        return lock;
    }
};

static std::vector<cf32> signal(double rate, double cfo, double seconds) {
    SynthConfig cfg;
    cfg.snrDb = 30;
    cfg.cfoHz = cfo;
    std::vector<cf32> v((size_t)(seconds * rate));
    makeMuseSynth(cfg, rate)->generate(v.data(), v.size());
    return v;
}

static std::vector<cf32> carrier(double hz, float amplitude, float noise, double seconds) {
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0, 1);
    std::vector<cf32> v((size_t)(seconds * 32e6));
    for (size_t i = 0; i < v.size(); i++) {
        const double a = std::remainder(2 * 3.14159265358979 * hz / 32e6 * (double)i, 2 * 3.14159265358979);
        v[i] = cf32(amplitude * (float)std::cos(a) + noise * g(rng), amplitude * (float)std::sin(a) + noise * g(rng));
    }
    return v;
}

static void same(const char* what, const Rx& a, const Rx& b) {
    CHECK(!a.pictures.empty() && a.pictures == b.pictures, "%s: other pictures (%zu, %zu)", what, a.pictures.size(), b.pictures.size());
    CHECK(!a.sound.empty() && a.sound == b.sound, "%s: other sound (%zu, %zu)", what, a.sound.size(), b.sound.size());
    CHECK(a.t.frames == b.t.frames && a.t.lines == b.t.lines && a.t.missed == b.t.missed && a.t.locks == b.t.locks, "%s: other counters", what);
}

int main() {
    const std::vector<cf32> sig = signal(32e6, 0, 0.16);
    const std::vector<cf32> noise = carrier(0, 0, 0.2f, 0.0503);

    // the caller's block sizes, with a search that rests in front
    Rx whole(32e6), odd(32e6), large(32e6);
    whole.feed(noise, 4096); whole.feed(sig, 4096);
    odd.feed(noise, 1777); odd.feed(sig, 1777);
    large.feed(noise, 65521); large.feed(sig, 65521);
    same("blocks of 1777", whole, odd);
    same("blocks of 65521", whole, large);

    // a signal behind noise, nothing at all, a carrier and a constant
    const struct { const char* what; double hz; float amplitude, noise; } before[] = {
        {"noise", 0, 0, 0.2f}, {"silence", 0, 0, 0}, {"constant", 0, 0.5f, 0}, {"carrier", 1.3e6, 0.5f, 0.01f}, {"strong carrier", -7e6, 50, 0.01f}};
    const std::vector<cf32> part(sig.begin(), sig.begin() + 32000 * 40);
    for (const auto& b : before) {
        Rx r(32e6);
        const std::vector<cf32> other = carrier(b.hz, b.amplitude, b.noise, 0.0311);
        r.feed(other, 32000);
        CHECK(r.t.state == 0 && r.t.locks == 0, "%s looks like a signal", b.what);
        const double first = r.feed(part, 3200);
        CHECK(first >= 0 && first < 10, "behind %s: line sync after %.1f ms", b.what, first);
        r.feed(other, 32000);
        CHECK(r.t.state == 0, "%s holds the receiver", b.what);
        const double second = r.feed(part, 3200);
        CHECK(second >= 0 && second < 10, "again behind %s: line sync after %.1f ms", b.what, second);
        printf("  behind %s: line sync after %.1f and %.1f ms\n", b.what, first, second);
    }

    // a change while it runs gives what a new receiver gives
    const std::vector<cf32> off = signal(32e6, 3e6, 0.16), fast = signal(40e6, 0, 0.16);
    Rx fresh(32e6), freshOff(32e6, 3e6), freshFast(40e6), used(32e6);
    fresh.feed(sig, 5000);
    freshOff.feed(off, 5000);
    freshFast.feed(fast, 5000);
    const std::vector<cf32> some(sig.begin() + 1234567, sig.begin() + 1234567 + 2500123);
    used.feed(some, 5000);
    used.forget(); used.rx.reset();
    used.feed(sig, 5000);
    same("reset", fresh, used);
    used.forget(); used.rx.setSignalOffset(3e6);
    used.feed(off, 5000);
    same("retune", freshOff, used);
    used.forget(); used.rx.setSignalOffset(0); used.rx.configure(40e6);
    used.feed(fast, 5000);
    same("other rate", freshFast, used);

    // fine tuning does not interrupt the picture, nonsense changes nothing
    const uint64_t locks = used.t.locks, frames = used.t.frames;
    used.rx.setSignalOffset(50e3);
    used.rx.setSignalOffset(std::nan(""));
    used.feed(fast, 5000);
    CHECK(used.t.locks <= locks + 1 && used.t.frames > frames, "fine tuning started anew");

    // broken samples: while it searches and in the middle of the picture
    const float inf = std::numeric_limits<float>::infinity();
    for (const float bad : {std::nanf(""), inf, -inf, 1e30f, 3e7f}) {
        Rx r(32e6);
        std::vector<cf32> x = sig;
        for (size_t i = 0; i < 100; i++) { x[i * 7] = cf32(bad, 0); x[2000000 + i * 7] = cf32(0.1f, bad); }
        const double lock = r.feed(x, 5000);
        CHECK(lock >= 0 && lock < 10 && r.t.state == 2 && r.t.frames >= 3 && r.t.locks == 1 && r.t.missed < 5,
              "samples of %g: lock %.1f ms, state %d, %llu frames, %llu locks, %llu missed", bad, lock, r.t.state, (unsigned long long)r.t.frames,
              (unsigned long long)r.t.locks, (unsigned long long)r.t.missed);
    }
    return testSummary("muse robust");
}
