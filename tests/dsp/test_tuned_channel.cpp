// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Only the tuned channel" (#1061), the filter: a tone in the channel keeps its level, tones beyond the edge are 60 dB down, the cut of the
// input changes no sample, the channel follows its offset, the noise floor beside the channel stays the capture's. With an argument: the cost.
#include "dect2/dsp/tuned_channel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static std::vector<cf32> tone(double fs, double hz, size_t n, float amp = 0.5f) {
    std::vector<cf32> x(n);
    for (size_t i = 0; i < n; i++) { const double p = 2 * M_PI * std::fmod(hz * (double)i / fs, 1.0); x[i] = cf32(amp * (float)std::cos(p), amp * (float)std::sin(p)); }
    return x;
}
// level of the line at hz in the second half, dB
static double levelDb(const std::vector<cf32>& x, double fs, double hz) {
    std::complex<double> s = 0; double w = 0; const size_t a = x.size() / 2;
    for (size_t i = a; i < x.size(); i++) {
        const double h = 0.5 - 0.5 * std::cos(2 * M_PI * (double)(i - a) / (double)(x.size() - a)), p = -2 * M_PI * std::fmod(hz * (double)i / fs, 1.0);
        s += h * std::complex<double>(x[i]) * std::polar(1.0, p); w += h;
    }
    return 20 * std::log10(std::abs(s) / w + 1e-12);
}
static std::vector<cf32> run(TunedChannel& t, const std::vector<cf32>& x, int cut) {   // cut 0: one call, else pieces of changing size
    std::vector<cf32> o; t.reset();
    for (size_t i = 0, k = 0; i < x.size(); k++) { const size_t c = std::min(x.size() - i, cut ? (size_t)(1 + (k * 7919) % (size_t)cut) : x.size()); t.process(x.data() + i, c, o); i += c; }
    return o;
}

int main(int argc, char**) {
    struct Case { double fs, off, lo, hi, trans; const char* name; };
    const Case cs[] = {
        {5e6, 0, -112e3, 112e3, 48e3, "GSM-R at 5"}, {2.4e6, 0, -15.5e3, 15.5e3, 6e3, "TETRA at 2.4"}, {20e6, 0, -15.5e3, 15.5e3, 6e3, "TETRA at 20"},
        {2e6, -250e3, -15.5e3, 15.5e3, 6e3, "25 kHz off the centre"}, {2e6, -20e3, -500, 3500, 1e3, "HF sideband"}, {48e3, 0, -500, 3500, 1e3, "sound card"},
        {20e6, 3e6, -4.1e6, 4.1e6, 200e3, "TV 8 MHz in 20"}, {10e6, 0, -4.1e6, 4.1e6, 200e3, "TV 8 MHz in 10"}, {2.4e6, 1.19e6, -15.5e3, 15.5e3, 6e3, "at the end of the capture"}};
    if (argc > 1) {
        for (const Case& c : cs) {
            TunedChannel t; t.configure(c.fs, c.off + c.lo, c.off + c.hi, c.trans);
            std::vector<cf32> x = tone(c.fs, c.off, 1 << 17), o; std::mt19937 g(1); std::normal_distribution<float> d(0, 0.01f);
            for (auto& v : x) v += cf32(d(g), d(g));
            const int reps = 200;
            t.process(x.data(), x.size(), o);
            std::vector<double> v;   // CPU time of each pass: the lower tenth is the program's own, the rest what other programs do to the caches
            for (int k = 0; k < reps; k++) { const clock_t t0 = clock(); o.clear(); t.process(x.data(), x.size(), o); v.push_back((double)(clock() - t0) / CLOCKS_PER_SEC * 1e9 / (double)x.size()); }
            std::sort(v.begin(), v.end());
            const double ns = v[v.size() / 10], md = v[v.size() / 2];
            printf("%-26s %6.3f Msps  %.2f ns a sample (median %.2f)  %.2f %% of a core (%.2f)  edge %.1f kHz  delay %.2f ms\n", c.name, c.fs / 1e6, ns, md, ns * c.fs * 1e-7, md * c.fs * 1e-7, t.transitionHz() / 1e3, t.delaySamples() / c.fs * 1e3);
        }
        return 0;
    }
    for (const Case& c : cs) {
        TunedChannel t; t.configure(c.fs, c.off + c.lo, c.off + c.hi, c.trans);
        const double lo = c.off + c.lo, hi = std::min(c.off + c.hi, c.fs / 2 - t.transitionHz()), e = t.transitionHz();
        const size_t n = std::max<size_t>(300000, (size_t)(6 * t.delaySamples()));
        for (double f : {lo, (lo + hi) / 2 + 37, hi}) {
            const double g = levelDb(run(t, tone(c.fs, f, n), 0), c.fs, f) - 20 * std::log10(0.5);
            CHECK(std::fabs(g) < 0.2, "%s: a tone in the channel at %+.0f Hz comes out at %+.2f dB", c.name, f, g);
        }
        for (double f : {lo - e, lo - 1.5 * e, hi + e, hi + 1.5 * e, 0.31 * c.fs, -0.27 * c.fs}) {
            if (std::fabs(f) >= c.fs / 2 || (f > lo - 0.99 * e && f < hi + 0.99 * e)) continue;
            const std::vector<cf32> o = run(t, tone(c.fs, f, n), 0);
            double p = 0; for (size_t i = o.size() / 2; i < o.size(); i++) p += std::norm(o[i]);
            const double g = levelDb(o, c.fs, f) - 20 * std::log10(0.5), all = 10 * std::log10(p / (double)(o.size() - o.size() / 2) / 0.25 + 1e-15);
            CHECK(g < -60 && all < -60, "%s: a tone %.0f Hz outside comes out at %.1f dB (all of the output %.1f)", c.name, f, g, all);
        }
        // a block of any size, and the constant delay
        std::mt19937 rng(5); std::normal_distribution<float> d(0, 0.02f);
        std::vector<cf32> x = tone(c.fs, (lo + hi) / 2, n); for (auto& v : x) v += cf32(d(rng), d(rng));
        const std::vector<cf32> a = run(t, x, 0);
        for (int cut : {97, 20000}) { const std::vector<cf32> b = run(t, x, cut); CHECK(a.size() == b.size() && !memcmp((const void*)a.data(), (const void*)b.data(), a.size() * sizeof(cf32)), "%s: pieces of up to %d samples change the output", c.name, cut); }
        CHECK(a.size() <= x.size() && a.size() + 65536 > x.size(), "%s: %zu samples in, %zu out", c.name, x.size(), a.size());
        std::vector<cf32> s = tone(c.fs, (lo + hi) / 2, n); for (size_t i = 0; i < n / 2; i++) s[i] = 0;   // a tone that begins half way: half its level at the delay
        const std::vector<cf32> so = run(t, s, 0); const size_t at = n / 2 + (size_t)std::lround(t.delaySamples());
        if (at < so.size() && std::string(c.name) != "at the end of the capture") CHECK(std::fabs(std::abs(so[at]) - 0.25 * (1 + (hi - lo + e) / c.fs)) < 0.03, "%s: the edge of a signal is not at the delay the filter states (%.3f)", c.name, std::abs(so[at]));
    }
    {   // the dial moves: the other signal comes through, the first one goes
        TunedChannel t; const double fs = 2.4e6;
        std::vector<cf32> x = tone(fs, 0, 300000), y = tone(fs, 400e3, 300000); for (size_t i = 0; i < x.size(); i++) x[i] += y[i];
        t.configure(fs, -15e3, 15e3, 6e3); const std::vector<cf32> a = run(t, x, 0);
        std::vector<cf32> b; t.configure(fs, 385e3, 415e3, 6e3); t.process(x.data(), x.size(), b);
        CHECK(levelDb(a, fs, 0) > -6.3 && levelDb(a, fs, 400e3) < -66, "before the move: %.1f and %.1f dB", levelDb(a, fs, 0), levelDb(a, fs, 400e3));
        CHECK(levelDb(b, fs, 400e3) > -6.3 && levelDb(b, fs, 0) < -66, "after the move: %.1f and %.1f dB", levelDb(b, fs, 400e3), levelDb(b, fs, 0));
    }
    for (double fs : {2.4e6, 20e6, 4e5}) {   // noise with a strong carrier elsewhere: the floor beside the channel, across its edge and in it is the capture's
        TunedChannel t; t.configure(fs, -15.5e3, 15.5e3, 6e3);
        std::mt19937 rng(9); std::normal_distribution<float> d(0, 0.01f);
        const size_t n = fs > 1e7 ? 6000000 : 1500000;
        std::vector<cf32> x = tone(fs, 0.2 * fs, n); for (auto& v : x) v += cf32(d(rng), d(rng));
        const std::vector<cf32> o = run(t, x, 0);
        Fft f(16384); std::vector<double> acc(16384, 0); std::vector<cf32> b(16384); int m = 0;
        for (size_t i = o.size() / 4; i + 16384 <= o.size(); i += 8192, m++) {
            for (size_t k = 0; k < 16384; k++) b[k] = o[i + k] * (float)(0.5 - 0.5 * std::cos(2 * M_PI * (double)k / 16384));
            f.forward(b.data()); for (size_t k = 0; k < 16384; k++) acc[k] += std::norm(b[k]);
        }
        const auto dens = [&](double a, double z) { double s = 0; int c = 0; for (int k = (int)std::floor(a / fs * 16384); k <= (int)std::ceil(z / fs * 16384); k++, c++) s += acc[(size_t)((k + 16384) & 16383)]; return 10 * std::log10(s / c / m / (16384 * 0.375 * 2e-4)); };
        const double in = dens(-12e3, 12e3), edge = dens(17e3, 20e3), nearBy = dens(25e3, 60e3), far = dens(0.15 * fs, 0.25 * fs);
        printf("floor at %.1f Msps against the capture's: channel %+.2f, its edge %+.2f, beside it %+.2f, where the strong carrier was %+.2f dB\n", fs / 1e6, in, edge, nearBy, far);
        CHECK(std::fabs(in) < 1 && std::fabs(edge) < 2 && std::fabs(nearBy) < 1.5 && std::fabs(far) < 1.5, "the floor is not the capture's at %.1f Msps", fs / 1e6);
    }
    { TunedChannel t; t.configure(2e6, -1.1e6, 1.1e6, 1e5); const std::vector<cf32> x = tone(2e6, 1e5, 5000), o = run(t, x, 700); CHECK(t.passesAll() && o.size() == x.size() && !memcmp((const void*)o.data(), (const void*)x.data(), x.size() * sizeof(cf32)), "a channel as wide as the capture changes the samples"); }
    printf(fails ? "%d failures\n" : "tuned channel ok\n", fails);
    return fails ? 1 : 0;
}
