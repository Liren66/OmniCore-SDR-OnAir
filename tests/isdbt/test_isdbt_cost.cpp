// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the receiver of a full ISDB-T channel costs (mode 3, one segment of QPSK and twelve of 64-QAM 3/4) with a good signal, with one just above
// its threshold, where the Viterbi decoder has to run over nearly everything, and on noise alone: all threads together, against a chain of
// dependent products timed in the same program. The ratio says little about the machine and much about the code.
#include "dect2/common/stable_random.h"
#include "dect2/isdbt/isdbt_gen.h"
#include "dect2/isdbt/isdbt_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::isdbt;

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

struct Result { double ns = 0; long good = 0, bad = 0; };   // ns for each sample; the packets of the part measured

// 1.8 s of signal to lock and to fill the interleavers, then 2.8 s measured; snrDb 99: noise alone
static Result receive(double snrDb) {
    const bool idle = snrDb > 90;
    Params p;
    p.mode = 3; p.guard = kGi8; p.partial = true;
    p.layer[0].segments = 1; p.layer[0].mod = kQpsk; p.layer[0].rate = kR23; p.layer[0].ti = 2;
    p.layer[1].segments = 12; p.layer[1].mod = k64Qam; p.layer[1].rate = kR34; p.layer[1].ti = 2;
    Generator gen(p, countingSource(5), 1);
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, 1.f);
    std::vector<float> noise(1 << 20);
    for (float& v : noise) v = g(rng);
    Result r;
    bool count = false;
    IsdbtReceiver rx;
    rx.configure(kSampleRate);
    rx.setPacketCallback([&](const uint8_t* q, size_t n, double) {
        for (size_t i = 0; i < n; i++) if (count) (!(q[188 * i + 1] & 0x80) && checkCountingPacket(q + 188 * i) ? r.good : r.bad)++;
    });
    std::vector<cf32> x, f;
    double cpu = 0, samples = 0, power = 0;
    for (int k = 0; k < 20; k++) {   // one frame (0.23 s) at a time: the generator's own time stays out
        gen.nextFrame(x);
        if (k == 0) { for (const cf32& v : x) power += std::norm(v); power /= (double)x.size(); }
        const float a = (float)std::sqrt(power / 2 * (idle ? 1 : std::pow(10.0, -snrDb / 10)));
        size_t j = rng() % 1000;
        for (cf32& v : x) { v = (idle ? cf32(0, 0) : v) + cf32(noise[j] * a, noise[j + 1] * a); j = j + 3 < noise.size() ? j + 2 : rng() % 1000; }
        if (k == 8) { rx.flush(); count = true; }
        const double t0 = processCpuSecs();
        for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
        if (k == 19) rx.flush();
        if (k >= 8) { cpu += processCpuSecs() - t0; samples += (double)x.size(); }
    }
    r.ns = cpu * 1e9 / samples;
    return r;
}

int main() {
    const double chain = chainNs();
    const Result good = receive(28), weak = receive(15), idle = receive(99);
    printf("  one product %.2f ns; a sample costs %.1f products at 28 dB (%ld packets, %ld bad), %.1f at 15 dB (%ld, %ld bad), %.1f on noise\n", chain, good.ns / chain, good.good, good.bad,
           weak.ns / chain, weak.good, weak.bad, idle.ns / chain);
    CHECK(good.good > 20000 && good.bad == 0, "28 dB: %ld good packets and %ld bad ones", good.good, good.bad);
    CHECK(weak.good + weak.bad > 20000, "15 dB: %ld good packets and %ld bad ones", weak.good, weak.bad);
    CHECK(idle.good + idle.bad == 0, "%ld packets out of noise", idle.good + idle.bad);
#ifdef __APPLE__
    const double room = 1, quiet = 1.5;
#else
    const double room = 5, quiet = 25;   // x86 on GitHub: 184, 225 and 15
#endif
    // measured on a Mac: 20, 31 and 0.9 (noise 1.9 before a look took every fourth sample first); 32 to 41 and 45 to 51 with a signal before the stages after the resampler worked in vectors
    CHECK(good.ns / chain < 30 * room, "a sample with a good signal costs %.1f products", good.ns / chain);
    CHECK(weak.ns / chain < 44 * room, "a sample with a weak signal costs %.1f products", weak.ns / chain);
    CHECK(idle.ns / chain < quiet, "a sample of noise costs %.1f products", idle.ns / chain);
    return testSummary("isdbt cost");
}
