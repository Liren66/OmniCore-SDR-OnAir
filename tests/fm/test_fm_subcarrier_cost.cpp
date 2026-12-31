// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the RDS2 and SCA subcarriers of an FM station cost: next to nothing on a station that has none (their channels rest), little with three RDS2 streams or
// with an SCA channel listened to. Against a chain of dependent products timed in the same program: the ratio says little about the machine and much
// about the code. And what resting must not cost: a carrier that comes later is read at once, an impulse neither wakes the channels for long nor hides
// a carrier, and a gap of lost samples does not take away what was there before it.
#include "dect2/common/stable_random.h"
#include "dect2/fm/fm_subcarrier.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;

static constexpr double kFm = 250000, kTurn = 6.283185307179586;
static constexpr size_t kBlock = 2048;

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

struct Station { double rds2 = 0, rds2From = 0, sca = 0, gapFrom = -1, gapTo = -1, impulseAt = -1; bool programme = true; float noise = 0.003f; };

// groups with good checkwords, one after the other, after the differential encoding
static std::vector<int> groupBits(uint16_t c, double secs) {
    static const uint32_t offset[4] = {0x0FC, 0x198, 0x168, 0x1B4};
    std::vector<int> v;
    int p = 0;
    while ((double)v.size() < secs * 1187.5 + 2)
        for (int b = 0; b < 4; b++) {
            c = (uint16_t)(c * 2053u + 13849u);
            uint32_t r = (uint32_t)c << 10;
            for (int i = 25; i >= 10; i--) if (r >> i & 1) r ^= 0x5B9u << (i - 10);
            const uint32_t w = (uint32_t)c << 10 | ((r & 0x3FF) ^ offset[b]);
            for (int i = 25; i >= 0; i--) { p ^= (int)(w >> i & 1); v.push_back(p); }
        }
    return v;
}

static std::vector<float> multiplex(const Station& s, double secs) {
    std::vector<float> v((size_t)(secs * kFm));
    std::mt19937 rng(5);
    dect2::normal_distribution<float> g(0.f, 1.f);
    const std::vector<int> d[4] = {groupBits(1, secs), groupBits(2, secs), groupBits(3, secs), groupBits(4, secs)};
    static const double carrier[4] = {57000, 66500, 71250, 76000};
    double ph = 0;
    for (size_t i = 0; i < v.size(); i++) {
        const double t = (double)i / kFm;
        double m = 0;
        if (s.programme) m += 0.3 * std::sin(kTurn * 1000 * t) + 0.09 * std::cos(kTurn * 19000 * t) + 0.15 * std::sin(kTurn * 1500 * t) * std::cos(kTurn * 38000 * t);
        const double sym = t * 1187.5, wave = std::sin(kTurn * (sym - std::floor(sym)));
        for (int k = s.programme ? 0 : 1; k < 4; k++) {
            const double a = k == 0 ? 0.04 : t >= s.rds2From ? s.rds2 : 0;
            if (a > 0) m += a * (d[k][(size_t)sym] ? wave : -wave) * std::cos(kTurn * carrier[k] * t + k);
        }
        if (s.sca > 0) { ph = std::fmod(ph + kTurn * (67000 + 4000 * std::sin(kTurn * 700 * t)) / kFm, kTurn); m += s.sca * std::cos(ph); }
        v[i] = (float)m + s.noise * g(rng);
        if (t >= s.gapFrom && t < s.gapTo) v[i] = 0;
    }
    if (s.impulseAt >= 0) v[(size_t)(s.impulseAt * kFm)] = 100.f;
    return v;
}

struct Result { double ns = 0; FmSubcarrierStatus st; double firstGroup[3] = {-1, -1, -1}; size_t audio = 0; };   // ns for each sample after `from` s
static Result receive(const std::vector<float>& v, double from, int listen = -1) {
    FmSubcarriers f;
    f.configure(kFm);
    f.setScaListen(listen);
    Result r;
    std::vector<float> a;
    double cpu = 0;
    size_t at = 0;
    while (at < v.size()) {   // a tenth of a second at a time, the status outside the time
        const size_t end = std::min(v.size(), at + (size_t)(kFm / 10));
        const bool count = (double)at >= from * kFm;
        const double t0 = threadCpuSecs();
        for (size_t o = at; o < end; o += kBlock) f.feed(&v[o], std::min(kBlock, end - o));
        if (count) cpu += threadCpuSecs() - t0;
        at = end;
        f.takeScaAudio(a);
        r.st = f.status();
        for (int i = 0; i < 3; i++) if (r.firstGroup[i] < 0 && r.st.rds2[i].groups) r.firstGroup[i] = (double)at / kFm;
    }
    r.audio = a.size();
    r.ns = cpu * 1e9 / ((double)v.size() - from * kFm);
    return r;
}

int main() {
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    const double chain = chainNs();
    Station plain, noise, rds2, sca;
    noise.programme = false; noise.noise = 0.2f; rds2.rds2 = 0.027; sca.sca = 0.1;
    const Result p = receive(multiplex(plain, 23), 3), n = receive(multiplex(noise, 23), 3), d = receive(multiplex(rds2, 23), 3), l = receive(multiplex(sca, 23), 3, 0);
    printf("  one product %.2f ns; a sample costs %.1f products on a plain station, %.1f on noise, %.1f with three RDS2 streams, %.1f with an SCA channel heard\n", chain, p.ns / chain,
           n.ns / chain, d.ns / chain, l.ns / chain);
    // measured on a Mac: 2.4, 2.3, 6 and 5.6 (before the channels rested and shared a first stage: 32 to 34 for each)
    CHECK(p.ns / chain < 6 * room, "a plain station costs %.1f products", p.ns / chain);
    CHECK(n.ns / chain < 6 * room, "noise costs %.1f products", n.ns / chain);
    CHECK(d.ns / chain < 14 * room, "three RDS2 streams cost %.1f products", d.ns / chain);
    CHECK(l.ns / chain < 14 * room, "an SCA channel costs %.1f products", l.ns / chain);
    for (int i = 0; i < 3; i++) CHECK(d.st.rds2[i].synced && d.st.rds2[i].groups > 240, "stream %d: %d groups", i + 1, (int)d.st.rds2[i].groups);
    CHECK(l.st.sca[0].present && l.audio > 22 * 48000, "SCA: %d, %d samples", l.st.sca[0].present, (int)l.audio);

    for (double impulse : {-1.0, 8.32}) {   // the carriers come while the channels rest; the impulse 20 ms later
        Station s = rds2;
        s.rds2From = 8.3; s.impulseAt = impulse;
        const Result r = receive(multiplex(s, 12), 3);
        for (int i = 0; i < 3; i++) CHECK(r.firstGroup[i] > 8.3 && r.firstGroup[i] < 9.1, "stream %d, on the air at 8.3 s: first group by %.1f s", i + 1, r.firstGroup[i]);
    }
    Station hit = plain;
    hit.impulseAt = 6;
    const Result h = receive(multiplex(hit, 16), 3);
    CHECK(h.ns / chain < 6 * room, "one impulse: %.1f products", h.ns / chain);
    Station gap = sca;
    gap.rds2 = 0; gap.gapFrom = 5; gap.gapTo = 6;
    const Result g = receive(multiplex(gap, 6), 3);
    CHECK(g.st.sca[0].present && std::fabs(g.st.sca[0].snrDb - l.st.sca[0].snrDb) < 1.5f, "after 1 s of zeros SCA: %d, %.1f dB, %.1f dB without", g.st.sca[0].present, g.st.sca[0].snrDb, l.st.sca[0].snrDb);
    return testSummary("fm subcarrier cost");
}
