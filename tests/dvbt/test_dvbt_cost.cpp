// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the DVB-T receiver costs (8K, 64-QAM 2/3, guard 1/4) with a good signal and on noise alone, all threads together, against a chain of
// dependent products timed in the same program: the ratio says little about the machine and much about the code. The error correction is also
// timed alone, from the equalised cells to the packets: on a good signal the Viterbi decoder has next to nothing to do.
#include "dect2/dsp/gen_util.h"
#include "dect2/dvbt/dvbt_fec.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/dvbt/dvbt_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
using namespace dect2;

static constexpr double kLeast = 0.5;   // seconds of processor time per measurement

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

struct Result { double ns = 0; uint64_t good = 0, bad = 0; int runs = 0; };   // ns for each sample of the signal

static Result receive(const std::vector<cf32>& x) {
    Result r;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        DvbtReceiver rx;
        rx.configure(64e6 / 7, 8);
        rx.setPacketCallback([&](const uint8_t* p, size_t n, double) { for (size_t i = 0; i < n; i++) (p[188 * i + 1] & 0x80 ? r.bad : r.good)++; });
        for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
        rx.flush();
        r.runs++;
        t = processCpuSecs();
    }
    r.ns = (t - t0) * 1e9 / ((double)x.size() * r.runs);
    return r;
}

static Result correct(const dvbt::Params& p, const std::vector<std::vector<cf32>>& cells, float n0) {
    Result r;
    const std::vector<float> noise(cells[0].size(), n0);
    std::vector<uint8_t> ts;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        dvbt::FecDecoder fec;
        fec.configure(p);
        ts.clear();
        for (size_t s = 0; s < cells.size(); s++) { fec.pushSymbol(cells[s].data(), noise.data(), (int)(s % 68), (int)(s / 68 % 4)); fec.takePackets(ts); }
        r.good += fec.stats().rsClean + fec.stats().rsCorrected;
        r.bad += fec.stats().rsFailed;
        r.runs++;
        t = processCpuSecs();
    }
    r.ns = (t - t0) * 1e9 / ((double)cells.size() * (dvbt::fftN(p.mode) + dvbt::guardSamples(p.mode, p.guard)) * r.runs);
    return r;
}

int main() {
    dvbt::Params p;
    p.mode = dvbt::k8K; p.mod = dvbt::k64Qam; p.guard = dvbt::kGi4; p.crHp = p.crLp = dvbt::kR23;
    dvbt::Generator gen(p);
    genutil::NoiseSource noise(3);
    const float sigma = (float)std::sqrt(0.5 * std::pow(10.0, -30 / 10.0));   // of one part of a sample, 30 dB below the signal
    std::vector<cf32> x, y;
    std::vector<std::vector<cf32>> cells;
    std::vector<uint8_t> roles;
    for (int s = 0; s < 68 * 12; s++) {   // 0.9 s
        dvbt::carrierRoles(p.mode, s % 68, roles);
        gen.nextSymbol(y);
        x.insert(x.end(), y.begin(), y.end());
        std::vector<cf32> c;
        for (size_t k = 0; k < gen.lastCarriers().size(); k++) if (roles[k] == 0) c.push_back(gen.lastCarriers()[k]);
        noise.add(c.data(), c.size(), sigma);
        cells.push_back(std::move(c));
    }
    noise.add(x.data(), x.size(), sigma);
    const double chain = chainNs();
    const Result fec = correct(p, cells, 2 * sigma * sigma), sig = receive(x);
    std::fill(x.begin(), x.end(), cf32(0, 0));
    noise.add(x.data(), x.size(), 0.5f);
    const Result idle = receive(x);
    printf("  one product %.2f ns; a sample costs %.1f products with a signal, %.1f of them for the error correction (timed alone), %.1f on noise\n", chain,
           sig.ns / chain, fec.ns / chain, idle.ns / chain);
    CHECK(sig.good > 9500u * (unsigned)sig.runs && sig.bad == 0, "%llu good packets and %llu bad ones in %d runs", (unsigned long long)sig.good, (unsigned long long)sig.bad, sig.runs);
    CHECK(fec.good > 9500u * (unsigned)fec.runs && fec.bad == 0, "alone: %llu good packets and %llu bad ones in %d runs", (unsigned long long)fec.good, (unsigned long long)fec.bad, fec.runs);
    CHECK(idle.good + idle.bad == 0, "%llu packets out of noise", (unsigned long long)(idle.good + idle.bad));
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 3;
#endif
    // measured on a Mac: 20.5, 7.5 and 8.4; when the Viterbi decoder ran over everything: 35, 27 and 8.4
    CHECK(sig.ns / chain < 41 * room, "a sample with a signal costs %.1f products", sig.ns / chain);
    CHECK(fec.ns / chain < 15 * room, "the error correction of a sample costs %.1f products", fec.ns / chain);
    CHECK(idle.ns / chain < 17 * room, "a sample of noise costs %.1f products", idle.ns / chain);
    return testSummary("dvbt cost");
}
