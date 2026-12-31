// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Every chosen MF/HF DSC channel inside a wide capture at once: calls at the same time on several channels, noise, a channel outside the
// capture, a call just before a reset or a retune, the sensitivity against a receiver tuned to the channel, and the processor time.
#include "dect2/common/stable_random.h"
#include "dect2/marine/marine_dsc.h"
#include "dect2/marine/marine_rx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::marine;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static constexpr double kPi = 3.14159265358979323846;

// One call: continuous phase FSK, 100 baud, the higher tone is bit 0
struct Tx {
    double hz = 0, start = 0;
    std::string from;
    std::vector<uint8_t> bits;
    double ph = 0;
    double end() const { return start + bits.size() * 0.01; }
};
static Tx call(double hz, const std::string& from, double start, int dots = 200) {
    Tx t; t.hz = hz; t.from = from; t.start = start;
    t.bits = dscFrameBits(dscBuildAllShips(from, 108, 109, 126, 82910, -1), 127, dots);
    return t;
}

// The air as one capture sees it: calls at amplitude 1 and white noise of `sigma` on each of I and Q
struct Air {
    double rate, centre, sigma;
    std::vector<Tx> tx;
    std::vector<float> gauss;
    uint64_t state = 0x9e3779b97f4a7c15ull, n = 0;
    Air(double r, double c, double s, uint64_t seed = 1) : rate(r), centre(c), sigma(s), gauss(65536) {
        std::mt19937 rng(5);
        dect2::normal_distribution<float> g(0.f, 1.f);
        for (float& v : gauss) v = g(rng);
        state ^= seed * 0x2545f4914f6cdd1dull;
    }
    void next(std::vector<cf32>& x) {
        const float s = (float)sigma;
        for (cf32& v : x) {
            state ^= state << 13; state ^= state >> 7; state ^= state << 17;
            v = cf32(gauss[state & 65535] * s, gauss[(state >> 32) & 65535] * s);
        }
        for (Tx& t : tx) {
            const long long first = (long long)std::ceil(t.start * rate), last = (long long)std::ceil(t.end() * rate);
            long long i = std::max<long long>(first - (long long)n, 0);
            const long long stop = std::min<long long>(last - (long long)n, (long long)x.size());
            while (i < stop) {
                const size_t bit = std::min(t.bits.size() - 1, (size_t)(((double)((long long)n + i) / rate - t.start) * 100.0));
                const long long bitEnd = (long long)std::ceil((t.start + (bit + 1) * 0.01) * rate) - (long long)n;
                const long long to = std::max(i + 1, std::min(stop, bitEnd));
                const double w = 2 * kPi * (t.hz - centre + (t.bits[bit] ? -85.0 : 85.0)) / rate;
                double re = std::cos(t.ph), im = std::sin(t.ph);
                const double cr = std::cos(w), ci = std::sin(w);
                t.ph = std::remainder(t.ph + w * (double)(to - i), 2 * kPi);
                for (; i < to; i++) {
                    x[(size_t)i] += cf32((float)re, (float)im);
                    const double r = re * cr - im * ci;
                    im = re * ci + im * cr; re = r;
                }
            }
        }
        n += x.size();
    }
};

struct Rx {
    MarineReceiver rx;
    MarineTelemetry last;
    uint64_t seq = 0;
    double cpu = 0;
    Rx(double rate, double centre, double dial, const std::vector<double>& list) {
        rx.configure(rate);
        rx.setSignalOffset(dial - centre);
        rx.setService(2);
        rx.setFrequencyHz(dial);
        rx.setParallelDsc(list);
    }
    void feed(const std::vector<cf32>& x) {
        const double t0 = threadCpuSecs();
        rx.feed(x.data(), x.size());
        cpu += threadCpuSecs() - t0;
        MarineTelemetry t;
        while (rx.telemetry(t, seq)) { seq = t.seq; last = t; }
    }
    int calls(double hz, const std::string& from) const {
        int k = 0;
        for (const auto& c : last.dsc) if (c.eccOk && c.fromMmsi == from && std::fabs(c.freqHz - hz) < 1.0) k++;
        return k;
    }
};

static void play(Air& air, Rx& rx, double secs) {
    std::vector<cf32> x(65536);
    const uint64_t end = air.n + (uint64_t)(secs * air.rate);
    while (air.n < end) {
        x.resize((size_t)std::min<uint64_t>(65536, end - air.n));
        air.next(x);
        rx.feed(x);
    }
}

// six calls at the same time in 10 Msps, two pairs of them 500 Hz apart and one of them on the dial; a seventh channel is outside
static void span() {
    const std::vector<double> in = {2187.5e3, 4207.5e3, 4208e3, 6312e3, 6312.5e3, 8414.5e3};
    std::vector<double> list = in;
    list.push_back(16804.5e3);
    Air air(10e6, 6300e3, 3.0);
    // neighbouring stations whose numbers differ in one digit only: their calls read almost the same
    for (size_t i = 0; i < in.size(); i++) air.tx.push_back(call(in[i], "23200000" + std::to_string(i + 1), 0.6));
    Rx rx(air.rate, air.centre, 6312e3, list);
    play(air, rx, air.tx[0].end() + 2.0);
    for (const Tx& t : air.tx) CHECK(rx.calls(t.hz, t.from) == 1, "%.1f kHz: %d calls", t.hz / 1e3, rx.calls(t.hz, t.from));
    CHECK(rx.last.dsc.size() == in.size(), "%zu calls listed, %zu sent", rx.last.dsc.size(), in.size());
    CHECK(rx.last.dscChannels.size() == list.size(), "%zu channels reported", rx.last.dscChannels.size());
    for (const auto& c : rx.last.dscChannels) {
        const bool inside = c.hz < 16e6;
        CHECK(c.inSpan == inside, "%.1f kHz: in the span %d", c.hz / 1e3, (int)c.inSpan);
        CHECK(c.calls == (inside ? 1u : 0u), "%.1f kHz: %u calls counted", c.hz / 1e3, c.calls);
    }
}

// one strong transmission, with the channel next to it listened to as well: listed once, on its own frequency
static void neighbour() {
    for (double hz : {4207.5e3, 4208e3}) {
        Air air(2.4e6, 4400e3, 0.05);
        air.tx.push_back(call(hz, "232000007", 0.6));
        Rx rx(air.rate, air.centre, 4400e3, {4207.5e3, 4208e3, 4208.5e3});
        play(air, rx, air.tx[0].end() + 2.0);
        CHECK(rx.calls(hz, "232000007") == 1 && rx.last.dsc.size() == 1, "%.1f kHz: %d calls there, %zu listed", hz / 1e3, rx.calls(hz, "232000007"), rx.last.dsc.size());
    }
}

static void noise() {
    Air air(2.4e6, 6300e3, 1.0);
    Rx rx(air.rate, air.centre, 6312e3, {5300e3, 6312e3, 6312.5e3, 6330e3, 7000e3});
    play(air, rx, 20);
    CHECK(rx.last.dsc.empty(), "%zu calls out of noise", rx.last.dsc.size());
    CHECK(!rx.last.dscChannels.empty(), "no channel report");
}

// a call that ends just before the radio is retuned or the receiver reset is still waiting for its other decodes: it must not be lost
static void cutShort() {
    for (int retune = 0; retune < 2; retune++) {
        Air air(1e6, 4300e3, 0.05);
        air.tx.push_back(call(4207.5e3, "232000008", 0.6));
        Rx rx(air.rate, air.centre, 4400e3, {4207.5e3});
        play(air, rx, air.tx[0].end() + 0.4);
        CHECK(rx.last.dsc.empty(), "the call is listed before it has waited");
        if (retune) rx.rx.setFrequencyHz(4390e3);
        else rx.rx.reset();
        play(air, rx, 0.6);
        CHECK(rx.calls(4207.5e3, "232000008") == 1, "%s: %d calls", retune ? "retune" : "reset", rx.calls(4207.5e3, "232000008"));
    }
}

// 40 weak calls: four channels at a time, ten times. A receiver tuned to each channel against one that takes all four from the capture.
static void sensitivity() {
    const std::vector<double> ch = {4080e3, 4150e3, 4207.5e3, 4330e3};
    const double sigma = 30.0;      // about half of the calls decode
    int direct = 0, bank = 0;
    for (int run = 0; run < 10; run++) {
        Air air(1e6, 4250e3, sigma, 100 + (uint64_t)run);
        for (size_t i = 0; i < ch.size(); i++) air.tx.push_back(call(ch[i], "2320001" + std::to_string(10 + run * 4 + (int)i), 0.6 + 0.013 * run, 20));
        std::vector<std::unique_ptr<Rx>> rx;
        for (double f : ch) rx.push_back(std::make_unique<Rx>(air.rate, air.centre, f, std::vector<double>{}));
        rx.push_back(std::make_unique<Rx>(air.rate, air.centre, 4600e3, ch));
        std::vector<cf32> x(65536);
        const uint64_t end = (uint64_t)((air.tx[0].end() + 2.0) * air.rate);
        while (air.n < end) {
            air.next(x);
            for (auto& r : rx) r->feed(x);
        }
        for (size_t i = 0; i < ch.size(); i++) {
            direct += rx[i]->calls(ch[i], air.tx[i].from) > 0;
            bank += rx.back()->calls(ch[i], air.tx[i].from) > 0;
        }
    }
    printf("  weak calls, of 40: %d with a receiver on the channel, %d from the wide capture\n", direct, bank);
    CHECK(direct >= 10 && direct <= 30, "the level is not near the threshold: %d of 40", direct);
    CHECK(bank >= direct - 3, "from the wide capture %d, tuned to the channel %d", bank, direct);
}

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

// 10 Msps with six channels in six bands, noise: the time of one sample in the whole receiver (measured on a Mac: 11)
static void cost() {
    Air air(10e6, 6300e3, 1.0);
    Rx rx(air.rate, air.centre, 6300e3, {2000e3, 3100e3, 4207.5e3, 6312e3, 8414.5e3, 10600e3});
    std::vector<cf32> x(65536);
    for (cf32& v : x) v = cf32(0, 0);
    air.next(x);
    for (int i = 0; i < 16; i++) rx.feed(x);
    rx.cpu = 0;
    double samples = 0;
    while (rx.cpu < 0.6) { rx.feed(x); samples += (double)x.size(); }
    const double chain = chainNs(), ns = rx.cpu * 1e9 / samples;
    printf("  one product %.2f ns; a sample at 10 Msps with six bands costs %.1f products (%.1f %% of a core)\n", chain, ns / chain, ns * air.rate / 1e7);
    CHECK(rx.last.parallel.size() == 6, "%zu channels in the capture", rx.last.parallel.size());
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(ns / chain < 25 * room, "a sample costs %.1f products", ns / chain);
}

int main() {
    span();
    neighbour();
    noise();
    cutShort();
    sensitivity();
    cost();
    if (fails) return 1;
    printf("ok\n");
    return 0;
}
