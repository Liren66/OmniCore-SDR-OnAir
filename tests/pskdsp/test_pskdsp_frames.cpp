// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PSK demodulator: a signal that starts after a stretch of noise delivers its frames. The receiver demodulates the last two seconds when
// it locks, so the loops run over the noise in front of the signal first. The frequency must not walk away there: from more than half of
// (symbol rate / order) away the carrier loop holds a false carrier, and the receiver is locked but never finds a sync word.
#include "dect2/pskdsp/pskdsp.h"
#include "dect2/pskdsp/pskdsp_rx.h"
#include "dect2/pskdsp/pskdsp_tel.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static const double kTwoPi = 6.28318530717958647692;

// noise, then the signal, and once more after a gap: the frequency at the end of each stretch, in symbol rates
static void loopOnNoise(pskd::Order o, const char* name, double offset) {
    pskd::GenSpec g;
    g.order = o; g.baud = 48000; g.fs = 192000; g.alpha = 0.35; g.offsetHz = offset * g.baud; g.esn0Db = 18;
    g.sync = pskd::parseBitsOrHex("1ACFFC1D"); g.payloadBits = 960; g.frames = 30; g.seed = 3;
    const std::vector<pskd::cf> s = pskd::generate(g);
    int wrong = 0;
    double worst = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
        std::mt19937 r(seed);
        std::normal_distribution<float> nd(0.f, 0.18f);
        std::vector<pskd::cf> quiet(200000);   // one second, 50 000 symbols
        for (auto& v : quiet) { const float a = nd(r), b = nd(r); v = pskd::cf(a, b); }
        pskd::Demod d;
        pskd::DemodConfig c;
        c.order = o; c.sps = g.fs / g.baud; c.alpha = g.alpha;
        d.configure(c);
        std::vector<pskd::cf> sym;
        for (int pass = 0; pass < 2; pass++) {
            d.process(quiet.data(), quiet.size(), sym);
            d.process(s.data(), s.size(), sym);
            const double err = std::fabs(d.stats().freq * g.fs / kTwoPi / g.baud - offset);
            worst = std::max(worst, err);
            if (err > 0.01) wrong++;
        }
    }
    printf("%-6s loop after noise: %d of 40 on a false carrier, worst %.4f of the symbol rate\n", name, wrong, worst);
    CHECK(wrong == 0, "%s: %d of 40 on a false carrier (worst %.3f of the symbol rate)", name, wrong, worst);
}

static bool startDelivers(const std::vector<cf32>& s, double fs, double dial, double lead, double sigma, uint32_t seed) {
    std::mt19937 r(seed);
    std::normal_distribution<float> nd(0.f, (float)sigma);
    PskdReceiver rx;
    rx.configure(fs);
    rx.setSignalOffset(dial);
    PskdSettings st;
    st.sync = "1ACFFC1D";
    rx.setSettings(st);
    const size_t n0 = (size_t)(lead * fs);
    std::vector<cf32> b(8192);
    PskdTelemetry t;
    for (size_t i = 0; i < n0 + s.size(); i += b.size()) {
        for (size_t k = 0; k < b.size(); k++) {
            const float re = nd(r), im = nd(r);
            b[k] = cf32(re, im);
            if (i + k >= n0 && i + k - n0 < s.size()) b[k] += s[i + k - n0];
        }
        rx.feed(b.data(), b.size());
    }
    rx.telemetry(t, 0);
    return t.state == 2 && t.syncs >= 10;
}

int main() {
    loopOnNoise(pskd::Order::Bpsk, "BPSK", 0.02);
    loopOnNoise(pskd::Order::Qpsk, "QPSK", 0.02);
    loopOnNoise(pskd::Order::Oqpsk, "OQPSK", 0.02);
    loopOnNoise(pskd::Order::Psk8, "8PSK", 0.01);

    // the whole receiver: 48 kBd at 18 dB, starts all over the search's half-second step
    const double fs = 1e6, baud = 48000;
    for (int o = 0; o < 2; o++) {
        SynthConfig g;
        g.modeOpt[0] = o; g.modeVal[0] = baud; g.cfoHz = 1500; g.snrDb = 200;
        std::vector<cf32> s((size_t)(1.4 * fs));
        makePskdSynth(g, fs)->generate(s.data(), s.size());
        const double sigma = 0.25 * std::sqrt(fs / baud / std::pow(10.0, 1.8) / 2);
        int good = 0;
        const int n = 12;
        for (int k = 0; k < n; k++) good += startDelivers(s, fs, -250e3, 0.15 + 0.08 * k, sigma, 100 + (uint32_t)k);
        printf("%s 48 kBd after noise: %d of %d starts with frames\n", o ? "QPSK" : "BPSK", good, n);
        CHECK(good >= n - 1, "%s 48 kBd: only %d of %d starts with frames", o ? "QPSK" : "BPSK", good, n);
    }
    return testSummary("pskdsp_frames");
}
