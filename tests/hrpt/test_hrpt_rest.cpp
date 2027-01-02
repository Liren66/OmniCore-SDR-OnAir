// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The HRPT receiver rests while there is only noise, wakes for a weak signal without losing more than its first frame, and finds a signal
// again that went away for a while with the transmitter running on. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/hrpt/hrpt_gen.h"
#include "dect2/hrpt/hrpt_rx.h"
#include "dect2/hrpt/hrpt_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static constexpr double kRate = 6e6;
static const char* const kName[] = {"auto", "MetOp", "FY-3", "NOAA"};

struct Rx {
    HrptReceiver rx;
    HrptTelemetry t;
    uint64_t seq = 0;
    explicit Rx(int v) { rx.configure(kRate); rx.setVariant(v); }
    void feed(const std::vector<cf32>& x) { rx.feed(x.data(), x.size()); if (rx.telemetry(t, seq)) seq = t.seq; }
};

// Noise at the level it has beside a signal of amplitude 0.25 with this Es/N0
struct Noise {
    std::mt19937 rng;
    dect2::normal_distribution<float> d;
    Noise(int v, double snr, uint32_t seed) : rng(seed), d(0.f, (float)(0.25 / std::sqrt(2 * std::pow(10.0, snr / 10) * hrptSymbolRate(v) / kRate))) {}
    void add(std::vector<cf32>& x) { for (auto& c : x) { const float a = d(rng), b = d(rng); c += cf32(a, b); } }
};

static HrptGenConfig config(int v, double snr, double cfo, uint32_t seed) {
    HrptGenConfig g;
    g.rate = kRate; g.variant = v; g.snrDb = snr; g.cfoHz = cfo; g.clockPpm = 10; g.seed = seed; g.lines = 400; g.amp = 0.25; g.phaseDeg = seed * 37 % 360;
    return g;
}

static void rests(int v) {
    Rx r(v);
    Noise n(v, 5, 11);
    std::vector<cf32> b(60000);
    const double total = 3 * kRate;
    for (double done = 0; done < total; done += (double)b.size()) { std::fill(b.begin(), b.end(), cf32(0, 0)); n.add(b); r.feed(b); }
    const double used = 1 - (double)r.rx.idleInputSamples() / total;
    printf("  %-5s noise: %.1f %% of the samples kept or demodulated, state %d\n", kName[v], 100 * used, r.t.state);
    CHECK(used < 0.1 && r.t.state == 0 && r.t.blocksOk == 0, "%s: %.0f %% of the noise used, state %d", kName[v], 100 * used, r.t.state);
}

// NOAA's own spectral lines may not hide it from the looks: the signal holds ten frames up to the last report
static void fromTheStart(uint32_t seed) {
    HrptGenerator gen(config(3, 0, 20e3, seed));
    Rx r(3);
    std::vector<cf32> b(60000);
    double first = 0;
    for (double done = 0; done < 1.8 * kRate; done += (double)b.size()) { gen.generate(b.data(), b.size()); r.feed(b); if (r.t.blocksOk == 0) first = done / kRate; }
    printf("  NOAA, 0 dB, seed %u: %llu frames, the first after %.2f s\n", seed, (unsigned long long)r.t.blocksOk, first);
    CHECK(r.t.blocksOk >= 9, "NOAA at 0 dB, seed %u: %llu frames", seed, (unsigned long long)r.t.blocksOk);
    CHECK(r.rx.idleInputSamples() < (uint64_t)(0.03 * kRate), "NOAA at 0 dB, seed %u: %.3f s let go by", seed, (double)r.rx.idleInputSamples() / kRate);
}

static void gap(int v, double snr, double secs, double hole, uint32_t seed, uint64_t least) {
    HrptGenerator gen(config(v, 99, 25e3, seed));
    Noise n(v, snr, seed + 70);
    Rx r(v);
    std::vector<cf32> b(60000);
    uint64_t ok[3];
    for (int part = 0; part < 3; part++) {
        // the last part has 0.3 s more: the report behind the last frames
        const double len = part == 1 ? hole : secs + 0.3 * part / 2;
        for (double done = 0; done < len * kRate - 1; done += (double)b.size()) {
            gen.generate(b.data(), b.size());
            if (part == 1) std::fill(b.begin(), b.end(), cf32(0, 0));
            n.add(b);
            r.feed(b);
        }
        ok[part] = r.t.blocksOk;
    }
    printf("  %-5s %.1f dB, seed %u: %llu frames, a gap of %.1f s, %llu frames; carrier %.0f Hz\n", kName[v], snr, seed, (unsigned long long)ok[0], hole, (unsigned long long)(ok[2] - ok[1]), r.t.cfoHz);
    CHECK(ok[2] - ok[1] >= least && std::fabs(r.t.cfoHz - 25e3) < 1000, "%s: %llu frames after a gap of %.1f s, carrier %.0f", kName[v], (unsigned long long)(ok[2] - ok[1]), hole, r.t.cfoHz);
}

int main() {
    for (int v = 1; v <= 3; v++) rests(v);
    for (uint32_t s = 1; s <= 3; s++) fromTheStart(s);
    for (uint32_t s = 1; s <= 4; s++) gap(3, 2, 1.0, 1.2, s, 5);
    for (double h : {0.3, 1.2}) { gap(1, 6, 0.4, h, 3, 150); gap(2, 4, 0.4, h, 3, 120); }
    printf(fails ? "hrpt rest: %d FAILED\n" : "hrpt rest: all passed\n", fails);
    return fails ? 1 : 0;
}
