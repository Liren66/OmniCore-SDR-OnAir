// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SELCAL calls on an FM channel with noise. The noise after an FM demodulator grows with the frequency, and the calls' tones end at 1.6 kHz: what
// lies above must not count against them (5.9 beta: a wider audio filter for the ZVEI tones cost SELCAL 2 dB).
#include "dect2/selcal/selcal_rx.h"
#include "dect2/selcal/selcal_tel.h"
#include "dect2/tones/tones_gen.h"
#include "dect2/common/stable_random.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main(int argc, char** argv) {
    const double snr = argc > 1 ? atof(argv[1]) : 8.7, fs = 1e6;
    const size_t block = 50000;
    unsigned heard = 0, sent = 0;
    for (int seed = 1; seed <= 6; seed++) {
        SynthConfig cfg;                         // three calls in 22 s, with speech between them
        cfg.mode = 241; cfg.snrDb = 60;
        auto gen = makeSelcalSynth(cfg, fs);
        std::mt19937 rng((unsigned)seed);
        dect2::normal_distribution<float> nd(0, 1);
        std::vector<cf32> pool((size_t)1 << 20), x(block);
        for (auto& v : pool) { const float a = nd(rng), b = nd(rng); v = cf32(a, b); }
        const float sg = (float)(0.4 * std::sqrt(std::pow(10.0, -snr / 10) * fs / 8000 / 2));   // the ratio is that in 8 kHz
        SelcalReceiver r;
        r.setSilent(true);
        r.configure(fs);
        r.setSignalOffset(-selcalTuning().tuneOffsetHz);
        for (double t = 0; t < 22; t += (double)block / fs) {
            gen->generate(x.data(), block);
            const cf32* z = &pool[rng() % (pool.size() - block)];
            for (size_t i = 0; i < block; i++) x[i] += z[i] * sg;
            r.feed(x.data(), block);
        }
        SelcalTelemetry t;
        r.telemetry(t, 0);
        sent += 3;
        for (const auto& c : t.calls) {
            heard++;
            CHECK(c.code == "AM-CP" || c.code == "DH-KS", "heard %s", c.code.c_str());
        }
    }
    printf("  %.1f dB: %u of %u calls\n", snr, heard, sent);
    CHECK(heard * 3 >= sent * 2, "%u of %u calls", heard, sent);
    return testSummary("selcal_noise");
}
