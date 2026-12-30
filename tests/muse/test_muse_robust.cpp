// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The MUSE receiver under real use: any block size, a late start, carriers, changes while it runs, broken samples.
#include "dect2/muse/muse_dsp.h"
#include "dect2/muse/muse_gen.h"
#include "dect2/muse/muse_rx.h"
#include <algorithm>
#include <cmath>
#include <ctime>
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

// `count` samples of a loop from sample `from` on, 25 dB above the noise in 20 MHz
static std::vector<cf32> cut(const std::vector<cf32>& loop, size_t from, size_t count) {
    std::mt19937 rng(5);
    std::normal_distribution<float> g(0, (float)(0.5 * std::sqrt(std::pow(10.0, -2.5) * 1.6 / 2)));
    std::vector<cf32> v(count);
    for (size_t i = 0; i < count; i++) v[i] = 0.5f * loop[(from + i) % loop.size()] + cf32(g(rng), g(rng));
    return v;
}

// Upright red and blue bars with hard edges
static void redBlue(double x, double, float* rgb) {
    const bool blue = (int)std::floor(x / 187) & 1;
    rgb[0] = blue ? 0.0f : 1.0f; rgb[1] = 0; rgb[2] = blue ? 1.0f : 0.0f;
}

static void colourEdges() {
    std::vector<float> levels = museTestFrame(0, redBlue);
    const std::vector<float> second = museTestFrame(1, redBlue);
    levels.insert(levels.end(), second.begin(), second.end());
    const std::vector<cf32> bars = museModulate(levels, 32e6);
    for (size_t k = 0; k < 8; k++) {
        Rx r(32e6);
        const double lock = r.feed(cut(bars, 100000 + k * 260417, 3200000), 4096);
        CHECK(lock >= 0 && lock < 5 && r.t.locks == 1 && r.t.blocksOk >= 1, "red and blue bars, start %zu: line sync after %.1f ms, %llu locks, %llu pictures",
              k, lock, (unsigned long long)r.t.locks, (unsigned long long)r.t.blocksOk);
    }
}

// A picture that holds the very shape of the sync, stronger than the sync itself: only the missing frame pulse gives it away
static void falseSync() {
    std::vector<float> levels = museTestFrame(0);
    for (int row = 0; row < muse::kLines; row++) {
        float* line = &levels[(size_t)row * muse::kCols];
        for (int c = 0; c < muse::kSyncCols; c++) {
            const float v = (float)muse::syncPolarity(row) * muse::syncShape(c);
            line[c] = 128 + 0.8f * v;
            if (row >= muse::kChromaRow[0]) line[40 + c] = 128 + v;
        }
    }
    const std::vector<cf32> loop = museModulate(levels, 32e6);
    Rx r(32e6);
    r.feed(cut(loop, 300000, 6400000), 4096);
    CHECK(r.t.locks == 2 && r.t.blocksOk >= 2, "a false sync in the picture: %llu locks, %llu pictures", (unsigned long long)r.t.locks,
          (unsigned long long)r.t.blocksOk);
}

// Frame pulses in only one of six frames: a place that had a pulse is kept. And a short signal, a fade before its first pulse, the signal again:
// the real place is not left out of the search
static void damagedPulses() {
    std::vector<float> levels;
    for (int f = 0; f < 6; f++) {
        std::vector<float> one = museTestFrame(f & 1);
        for (int row = 0; f > 0 && row < 2; row++) std::fill(&one[(size_t)row * muse::kCols + muse::kSyncCols], &one[(size_t)row * muse::kCols] + muse::kCols, 128.0f);
        levels.insert(levels.end(), one.begin(), one.end());
    }
    const std::vector<cf32> loop = museModulate(levels, 32e6);
    Rx r(32e6);
    r.feed(cut(loop, loop.size() / 60 * 53, loop.size() * 2), 4096);   // from inside the last frame: the good pulse comes with the next
    CHECK(r.t.locks == 1 && r.t.frames >= 10, "damaged frame pulses: %llu locks, %llu pictures", (unsigned long long)r.t.locks, (unsigned long long)r.t.frames);
}

static void fadeBeforePulse() {
    std::vector<float> levels = museTestFrame(0);
    const std::vector<float> second = museTestFrame(1);
    levels.insert(levels.end(), second.begin(), second.end());
    const std::vector<cf32> loop = museModulate(levels, 32e6);
    uint64_t locks = 0;
    for (size_t k = 0; k < 8; k++) {
        std::vector<cf32> v = cut(loop, 100000 + k * 260417, 1600000);
        const std::vector<cf32> gap = carrier(0, 0, 0.02f, 0.003);
        std::copy(gap.begin(), gap.end(), v.begin() + 128000);
        Rx r(32e6);
        r.feed(v, 4096);
        locks += r.t.locks;
    }
    CHECK(locks == 16, "a fade before the first frame pulse: %llu locks in 8 runs, 16 wanted", (unsigned long long)locks);
}

// Line syncs in only so many of every eight lines, and a weaker one in every line if wanted; nothing else
static uint64_t locksWith(int present, float gain, float other = 0) {
    std::vector<float> levels((size_t)800 * muse::kCols, 128.0f);
    for (int row = 0; row < 800; row++)
        for (int c = 0; c < muse::kSyncCols; c++) {
            float* line = &levels[(size_t)row * muse::kCols];
            const float v = ((row & 1) ? 1.0f : -1.0f) * muse::syncShape(c);
            if (row * present % 8 < present) line[c] += gain * v;
            line[200 + c] += other * v;
        }
    Rx r(32e6);
    r.feed(cut(museModulate(levels, 32e6), 5000, 700000), 4096);
    return r.t.locks;
}

// The processor time of `work`, the best of three
template <class F> static double cpu(F work) {
    double best = 1e9;
    for (int k = 0; k < 3; k++) {
        const std::clock_t from = std::clock();
        work(k);
        best = std::min(best, (double)(std::clock() - from) / CLOCKS_PER_SEC);
    }
    return best;
}

int main() {
    colourEdges();
    falseSync();
    damagedPulses();
    fadeBeforePulse();
    CHECK(locksWith(5, 1.0f) == 1, "syncs in five of eight lines are not enough");
    CHECK(locksWith(4, 1.4f) == 0, "syncs in four of eight lines are enough");
    CHECK(locksWith(4, 1.7f, 0.7f) == 1, "the second best place is not tried");

    // a tone that is no multiple of half the line rate
    std::vector<cf32> tone(6400000);
    for (size_t i = 0; i < tone.size(); i++) {
        const double a = 1.5e6 / 400e3 * std::cos(2 * 3.14159265358979 * (double)(i % 80) / 80);
        tone[i] = cf32((float)std::cos(a), (float)std::sin(a));
    }
    Rx toned(32e6);
    toned.feed(cut(tone, 40, tone.size()), 4096);   // half a period on: the place where it once was taken for one
    CHECK(toned.t.locks == 0, "an FM tone of 400 kHz looks like a signal");

    // the start at a high rate, against a fixed amount of arithmetic
    volatile double sink = 0;
    const double unit = cpu([&](int) { double x = 0; for (int i = 0; i < 1000000; i++) x += std::cos(x + i); sink = x; });
    const double start = cpu([&](int k) { muse::RxBank bank; bank.design(245.76e6 + k); });
    printf("  start at 245.76 MHz: %.2f ms, a million cosines %.2f ms\n", 1000 * start, 1000 * unit);
    CHECK(start < 3 * unit, "the start takes %.1f ms", 1000 * start);

    const std::vector<cf32> sig = signal(32e6, 0, 0.16);
    const std::vector<cf32> noise = carrier(0, 0, 0.2f, 0.0503);

    // the caller's block sizes, with a search that rests in front
    Rx whole(32e6), odd(32e6), large(32e6);
    whole.feed(noise, 4096); whole.feed(sig, 4096);
    odd.feed(noise, 1777); odd.feed(sig, 1777);
    large.feed(noise, 65521); large.feed(sig, 65521);
    same("blocks of 1777", whole, odd);
    same("blocks of 65521", whole, large);

    // a recording that ends right behind its third frame has all the pictures of a longer one
    Rx longer(32e6);
    longer.feed(std::vector<cf32>(sig.begin(), sig.begin() + 3200000 + 8192), 4096);
    for (const size_t block : {(size_t)4096, (size_t)1777, (size_t)1 << 22}) {
        Rx r(32e6);
        r.feed(std::vector<cf32>(sig.begin(), sig.begin() + 3200000 + 128), block);
        CHECK(r.t.frames == longer.t.frames && r.t.frames >= 2, "end of a recording, blocks of %zu: %llu of %llu pictures", block, (unsigned long long)r.t.frames,
              (unsigned long long)longer.t.frames);
    }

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
