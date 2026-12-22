// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #955: the narrow amateur DVB-T widths (1 MHz, 500, 333, 250 and 125 kHz, EN 300 744 with the elementary period scaled by the width) as a radio
// delivers them: at the 2 Msps the app asks for (2.4 Msps, an RTL-SDR's rate, for one), with noise across the whole capture, the radio's tuning
// error (a few ppm at 435 MHz, many carriers at these widths), and a channel recorded 250 kHz beside the centre, which the receiver has to find
// and move to the centre before its resampler. Every case must decode the TPS and the transport stream.
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/common/stable_random.h"
#include "dect2/dvbt/dvbt_rx.h"
#include "dect2/dsp/resampler.h"
#include "dect2/t2/t2.h"
#include "../common/jobs.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
using namespace dect2;
using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

namespace {
struct Case { const char* name; double bw; int mode, mod, cr; double inRate, cfoHz, offHz, snrDb; int frames; };
struct Result { bool tps = false; size_t good = 0, bad = 0; RxTelemetry tel; };

Result run(const Case& c) {
    const double fn = nativeRateHz(c.bw);
    dvbt::Params p; p.mode = c.mode; p.guard = dvbt::kGi8; p.mod = c.mod; p.crHp = c.cr; p.crLp = c.cr;
    uint32_t counter = 0;
    dvbt::Generator gen(p, [&](uint8_t* pkt) {
        pkt[0] = 0x47; pkt[1] = 0x01; pkt[2] = 0x00; pkt[3] = 0x10;
        memcpy(pkt + 4, &counter, 4);
        for (int i = 8; i < 188; i++) pkt[i] = (uint8_t)(counter * 31 + i * 7);
        counter++;
    });
    DvbtReceiver rx;
    rx.configure(c.inRate, c.bw);
    Result r;
    rx.setPacketCallback([&](const uint8_t* pk, size_t n, double) {
        for (size_t i = 0; i < n; i++) {
            const uint8_t* q = pk + i * 188;
            uint32_t v; memcpy(&v, q + 4, 4);
            bool ok = !(q[1] & 0x80) && q[0] == 0x47 && q[1] == 0x01 && q[2] == 0x00;
            for (int j = 8; j < 188 && ok; j++) ok = q[j] == (uint8_t)(v * 31 + j * 7);
            if (ok) r.good++; else if (r.good) r.bad++;
        }
    });
    RationalResampler up;
    CHECK(up.configure(fn, c.inRate), "%s: no resampler from %.0f to %.0f", c.name, fn, c.inRate);
    std::mt19937 rng(11);
    dect2::normal_distribution<float> nd(0, 1);
    // the signal has unit power: noise of that power over the native band, spread over the whole capture
    const float sigma = (float)(std::pow(10.0, -c.snrDb / 20.0) / std::sqrt(2.0) * std::sqrt(c.inRate / fn));
    const double dCfo = 2 * M_PI * c.cfoHz / fn, dOff = 2 * M_PI * c.offHz / c.inRate;
    double aCfo = 0, aOff = 0;
    std::vector<cf32> sym, chunk, in;
    chunk.assign((size_t)(0.02 * fn), cf32(0, 0));   // some lead-in before the signal
    for (int s = 0; s <= c.frames * 68; s++) {
        if (s > 0) {
            gen.nextSymbol(sym);
            chunk = sym;
        }
        for (auto& v : chunk) { v *= cf32((float)std::cos(aCfo), (float)std::sin(aCfo)); aCfo = std::fmod(aCfo + dCfo, 2 * M_PI); }
        in.clear();
        up.process(chunk.data(), chunk.size(), in);
        for (auto& v : in) {
            v = v * cf32((float)std::cos(aOff), (float)std::sin(aOff)) + cf32(nd(rng), nd(rng)) * sigma;
            aOff = std::fmod(aOff + dOff, 2 * M_PI);
        }
        rx.feed(in.data(), in.size());
    }
    rx.flush();
    rx.telemetry(r.tel, 0);
    r.tps = r.tel.dvbt.tpsOk;
    return r;
}
}  // namespace

int main() {
    const Case cases[] = {
        {"1 MHz 2K QPSK 1/2, 2 Msps, +3 kHz",         1.0,      dvbt::k2K, dvbt::kQpsk,  dvbt::kR12, 2e6,   3000,  0,     16, 8},
        {"1 MHz 8K 16-QAM 1/2, 2 Msps, -2 kHz",       1.0,      dvbt::k8K, dvbt::k16Qam, dvbt::kR12, 2e6,  -2000,  0,     20, 4},
        {"500 kHz 2K 16-QAM 1/2, 2 Msps, -2.5 kHz",   0.5,      dvbt::k2K, dvbt::k16Qam, dvbt::kR12, 2e6,  -2500,  0,     20, 6},
        {"333 kHz 2K QPSK 2/3, 2 Msps, +1.8 kHz",     1.0 / 3,  dvbt::k2K, dvbt::kQpsk,  dvbt::kR23, 2e6,   1800,  0,     16, 6},
        {"250 kHz 2K QPSK 1/2, 2 Msps, -3 kHz",       0.25,     dvbt::k2K, dvbt::kQpsk,  dvbt::kR12, 2e6,  -3000,  0,     16, 6},
        {"125 kHz 2K QPSK 1/2, 2 Msps, +2 kHz",       0.125,    dvbt::k2K, dvbt::kQpsk,  dvbt::kR12, 2e6,   2000,  0,     16, 6},
        {"125 kHz 2K QPSK 1/2, 2.4 Msps, -1.5 kHz",   0.125,    dvbt::k2K, dvbt::kQpsk,  dvbt::kR12, 2.4e6, -1500, 0,     16, 6},
        {"125 kHz 2K QPSK 1/2, 250 kHz off centre",   0.125,    dvbt::k2K, dvbt::kQpsk,  dvbt::kR12, 2e6,   500,   250e3, 16, 6},
    };
    testjobs::Jobs jobs;
    for (const auto& c : cases) {
        jobs.add([&c] {
            const Result r = run(c);
            const bool ok = r.tps && r.tel.dvbt.mode == c.mode && r.tel.dvbt.mod == c.mod && r.tel.dvbt.crHp == c.cr && r.good > 50 && r.bad * 20 <= r.good + r.bad;
            jprintf("%-44s tps %d  CFO %+.0f Hz  good %zu bad %zu  %s\n", c.name, r.tps, r.tel.cfoHz, r.good, r.bad, ok ? "OK" : "FAILED");
            CHECK(ok, "%s", c.name);
            CHECK(!r.tps || std::fabs(r.tel.cfoHz - (c.cfoHz + c.offHz)) < 200, "%s: offset measured %.0f Hz, sent %.0f", c.name, r.tel.cfoHz, c.cfoHz + c.offHz);
        });
    }
    jobs.run();
    jprintf(fails ? "narrow DVB-T tests FAILED\n" : "narrow DVB-T tests passed\n");
    return fails ? 1 : 0;
}
