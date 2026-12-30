// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The features every signal is measured by, whatever its class (sig_ident.h, sig_likeness.h): one synthetic signal for each, with the value it was
// made with, and what the comparison does with them.
#include "dect2/common/stable_random.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/sig_ident.h"
#include <cmath>
#include <cstdio>
#include <random>
using namespace dect2;

static int fails = 0;
static void check(const char* what, double got, double lo, double hi) {
    const bool ok = got >= lo && got <= hi;
    printf("%s %s: %.4g (%.4g .. %.4g)\n", ok ? "ok  " : "FAIL", what, got, lo, hi);
    fails += !ok;
}
static const double kFs = 48000;
static std::mt19937 rng(5);
static sigid::Result run(std::vector<cf32> x, double fs, double half) {
    dect2::normal_distribution<double> d(0, 0.02);
    for (cf32& v : x) v += cf32((float)d(rng), (float)d(rng));
    sigid::Options o; o.loHz = -half; o.hiHz = half;
    return sigid::identify(x.data(), x.size(), fs, o);
}
template <class F> static std::vector<cf32> fmSignal(F hz) {   // instantaneous frequency hz(i)
    std::vector<cf32> x(96000); double ph = 0;
    for (size_t i = 0; i < x.size(); i++) { ph += 2 * M_PI * hz(i) / kFs; x[i] = cf32((float)std::cos(ph), (float)std::sin(ph)); }
    return x;
}

int main() {
    {   // the tone of an FM signal and its share; a sine has a kurtosis of 1.5 and an rms of 0.71 of its deviation
        const sigid::Features f = run(fmSignal([](size_t i) { return 2500 * std::sin(2 * M_PI * 1000 * i / kFs); }), kFs, 6000).f;
        check("tone of the discriminator, Hz", f.toneHz, 995, 1005);
        check("its share", f.toneShare, 0.8, 1.01);
        check("kurtosis of the discriminator, sine", f.discKurt, 1.4, 1.7);
        check("rms of the discriminator, Hz", f.discStd * f.obwHz, 1600, 1950);
    }
    {   // the symbol clock of a 2FSK in the discriminator
        std::vector<int> b(4000); for (int& v : b) v = (int)(rng() & 1);
        double s = 0;
        const sigid::Features f = run(fmSignal([&](size_t i) { s += 0.25 * ((b[i / 20] ? 2000 : -2000) - s); return s; }), kFs, 6000).f;
        check("clock line of the discriminator, Bd", f.discLineHz, 2395, 2405);
        check("kurtosis of the discriminator, two tones", f.discKurt, 0.9, 1.4);
    }
    {   // an AM carrier with a 90 Hz tone: the slow line of the envelope
        std::vector<cf32> x(96000);
        for (size_t i = 0; i < x.size(); i++) x[i] = cf32((float)(1 + 0.5 * std::sin(2 * M_PI * 90 * i / kFs)), 0);
        check("slow line of the envelope, Hz", run(x, kFs, 2000).f.slowLineHz, 89, 91);
    }
    {   // QPSK pulses: the symbol clock in the envelope; keyed on 40 % of the time: the level quantiles; one edge 12 dB lower: the profile
        std::vector<cf32> x(96000), y;
        for (size_t k = 0; k < x.size() / 16; k++) { const cf32 s((rng() & 1) ? 1.f : -1.f, (rng() & 1) ? 1.f : -1.f); for (int i = 0; i < 16; i++) x[k * 16 + (size_t)i] = s * (float)std::sin(M_PI * (i + 0.5) / 16); }
        check("clock line of the envelope, Bd", run(x, kFs, 5000).f.envLineHz, 2990, 3010);
        y = x;
        for (size_t i = 0; i < y.size(); i++) if (i / 4800 % 5 >= 2) y[i] = 0;
        const sigid::Features f = run(y, kFs, 5000).f;
        check("10 % quantile of the level, dB", f.levelLowDb, -30, -10);
        check("90 % quantile of the level, dB", f.levelHighDb, 3, 6);
    }
    {
        std::vector<cf32> x(96000); dect2::normal_distribution<double> d(0, 1);
        cf32 lo(0, 0), hi(0, 0); (void)hi;   // two flat halves: -5 .. 0 kHz strong, 0 .. 5 kHz 12 dB weaker
        std::vector<double> ph(200), am(200);
        for (int k = 0; k < 200; k++) { ph[(size_t)k] = 6.283 * (rng() % 1000) / 1000.0; am[(size_t)k] = k < 100 ? 0.1 : 0.025; }
        for (size_t i = 0; i < x.size(); i++) { lo = cf32(0, 0); for (int k = 0; k < 200; k++) { const double a = 2 * M_PI * (-4975 + 50.0 * k + 0.37 * std::sin(k)) * i / kFs + ph[(size_t)k]; lo += cf32((float)(am[(size_t)k] * std::cos(a)), (float)(am[(size_t)k] * std::sin(a))); } x[i] = lo; }
        const sigid::Features f = run(x, kFs, 6000).f;
        check("profile, left over right quarter, dB", (f.profile[1] + f.profile[2]) / 2 - (f.profile[9] + f.profile[10]) / 2, 8, 16);
    }
    {   // GSM-R is not an FM broadcast
        const ModeTuning* mt = modeTuningById("gsmr");
        int std = 0; for (int s = 8; s < 200; s++) if (modeTuning(s) == mt) std = s;
        SynthConfig sc; sc.snrDb = 60; sc.mode = std;
        double fs = mt->sampleRate;
        auto g = makeModeSynth(std, sc, fs);
        std::vector<cf32> x((size_t)(fs * sigid::captureSeconds(fs)));
        g->generate(x.data(), x.size());
        const sigid::Result r = sigid::identify(x.data(), x.size(), fs);
        const std::string id = r.cands.empty() ? "" : r.cands[0].modeId;
        printf("GSM-R: %s\n", r.headline.c_str());
        check("GSM-R is named GSM-R", id == "gsmr", 1, 1);
    }
    printf(fails ? "%d checks failed\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
