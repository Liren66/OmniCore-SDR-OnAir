// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Spektrum DSM receiver must stay cheap on noise and with a transmitter on the air. Measured against a chain of products that each wait for the
// one before, timed in the same program, so the processor does not matter. And every packet of a longer stretch arrives, whatever blocks are fed.
#include "dect2/rclink/rc_rx.h"
#include "dect2/rclink/rc_tel.h"
#include "rc_test_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cstdio>
#include <vector>
using namespace dect2;
using namespace dect2::rclink;
using namespace rctest;

constexpr double kRate = 8e6, kLeast = 0.4;   // s of processor time in each measurement
// products an input sample
#ifdef __APPLE__
constexpr double kMostNoise = 6.5, kMostSignal = 19;   // measured: 3.2 and 9; one spectrum after the other and 40 searches: 8.4 and 2300
#else
constexpr double kMostNoise = 26, kMostSignal = 76;    // the other compilers need two to five times more of the same chain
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

static double cost(const std::vector<cf32>& x) {   // products a sample
    RcLinkReceiver rx;
    rx.setProtocols(Dsm); rx.configure(kRate); rx.setCenterHz(2440e6);
    double best = 1e9;
    for (int k = 0; k < 3; k++) {   // the best of three: other programs run too
        const double one = product();
        double t = 0, n = 0;
        while (t < kLeast) {
            const double t0 = threadCpuSecs();
            for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
            t += threadCpuSecs() - t0; n += (double)x.size();
        }
        best = std::min(best, t / n / one);
    }
    return best;
}

static std::vector<std::string> framesOf(const std::vector<cf32>& x, size_t block) {
    RcLinkReceiver rx;
    rx.setProtocols(Dsm); rx.configure(kRate); rx.setCenterHz(2440e6);
    for (size_t i = 0; i < x.size(); i += block) rx.feed(&x[i], std::min(block, x.size() - i));
    rx.flush();
    RcTelemetry t;
    rx.telemetry(t, 0);
    std::vector<std::string> o;
    for (const RcFrame& f : t.frames) o.push_back(f.id + " " + f.detail + " " + std::to_string(f.freqHz));
    return o;
}

int main() {
    std::vector<cf32> x((size_t)(0.25 * kRate));
    addNoise(x, 0.05, 5);
    const double quiet = cost(x);
    int sent = 0;
    const uint8_t id[4] = {0x12, 0x34, 0x56, 0x79};
    const int ix[7] = {1, 5, 2, 3, 0, 4, -1};
    for (double t = 0.002; t < 0.245; t += 0.0055, sent++) {
        const int ch = sent & 1 ? 42 : 38;
        const uint16_t val[7] = {(uint16_t)(0x100 + sent), 0x400, 0x6AA, 0x400, 0x300, 0x500, 0};
        addGfsk(x, (size_t)(t * kRate), dsmChips(dsmCodes(dsmPnRow(ch, true), dsmSopColumn(id)), dsmDataPacket(id, true, sent & 1, 11, ix, val), 0x1234), 1e6, 250e3, kRate, (ch - 40) * 1e6, 0.4f);
    }
    // the frames first: the old receiver takes minutes for the cost with a signal
    const std::vector<std::string> a = framesOf(x, 65536);
    printf("%zu of %d packets\n", a.size(), sent);
    CHECK((int)a.size() == sent, "%zu of %d packets", a.size(), sent);
    if (quiet < kMostNoise) {
        for (size_t block : {(size_t)1000, (size_t)100000, x.size()}) CHECK(framesOf(x, block) == a, "blocks of %zu samples give other frames", block);
        const double busy = cost(x);
        printf("with a signal: %.2f products a sample\n", busy);
        CHECK(cpuClockCoarse() || busy < kMostSignal, "with a signal %.2f products a sample", busy);
    }
    printf("noise: %.2f products a sample\n", quiet);
    CHECK(cpuClockCoarse() || quiet < kMostNoise, "noise: %.2f products a sample", quiet);
    return testSummary("rclink dsm cost");
}
