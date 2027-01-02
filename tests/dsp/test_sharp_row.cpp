// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sharp waterfall row (dsp/sharp_row.h): a steady tone as thin as in the long transform, a 5 ms burst as short as in the short one,
// a weak tone and the noise as today, the ordinary frames bit-identical. --long-only: the rows without the merge (must fail).
// --cost: the extra CPU time at 10 Msps.
#include "dect2/dsp/spectrum.h"
#include "dect2/dsp/zoom_spectrum.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
static void check(bool ok, const char* w) { printf("%s: %s\n", ok ? "ok  " : "FAIL", w); if (!ok) fails++; }
using Rows = std::vector<std::vector<float>>;

static double kFs = 240e3;
static size_t kLong = 65536, kShort = 1024;
static double lin(double db) { return std::pow(10.0, db / 10); }
static double db(double p) { return 10 * std::log10(std::max(p, 1e-30)); }
static size_t bin(double hz, size_t n) { return (size_t)std::lround(hz / kFs * n) + n / 2; }

static double bandPow(const std::vector<float>& r, double lo, double hi) {
    double s = 0; const size_t a = bin(lo, r.size()), b = bin(hi, r.size());
    for (size_t i = a; i < b; i++) s += lin(r[i]);
    return s;
}
static double widthHz(const Rows& rows, double hz) {   // the -6 dB width of the mean spectrum round hz
    const size_t n = rows[0].size(), c = bin(hz, n), r = std::min<size_t>(n / 8, 400);
    std::vector<double> m(2 * r + 1, 0.0);
    for (auto& f : rows) for (size_t i = 0; i < m.size(); i++) m[i] += lin(f[c - r + i]);
    const size_t p = (size_t)(std::max_element(m.begin(), m.end()) - m.begin());
    size_t a = p, b = p;
    while (a > 0 && m[a - 1] > m[p] / 4) a--;
    while (b + 1 < m.size() && m[b + 1] > m[p] / 4) b++;
    return (double)(b - a + 1) * kFs / n;
}
struct Burst { double ms, peakDb; };
static Burst burstLen(const Rows& rows, size_t from, size_t to, double lo, double hi) {   // the rows within 10 dB of the strongest one
    double noise = 0; size_t k = 0;
    for (size_t i = to; i < std::min(rows.size(), to + 10); i++) { noise += bandPow(rows[i], lo, hi); k++; }
    noise /= std::max<size_t>(1, k);
    double pk = 0; std::vector<double> e;
    for (size_t i = from; i < to; i++) { e.push_back(std::max(0.0, bandPow(rows[i], lo, hi) - noise)); pk = std::max(pk, e.back()); }
    int n = 0; for (double v : e) n += v > pk / 10;
    return {n * 33.0, db(pk)};
}

static double cpu() { return (double)clock() / CLOCKS_PER_SEC; }
static void cost() {
    std::mt19937 rng(3); std::vector<cf32> x(330000);
    dect2::normal_distribution<float> nd(0.f, 0.1f);
    for (auto& v : x) v = cf32(nd(rng), nd(rng));
    for (size_t n : {size_t(32768), size_t(524288), size_t(1) << 20}) {
        double t[2] = {1e9, 1e9};
        for (int rep = 0; rep < 3; rep++) for (int on = 0; on < 2; on++) {
            SpectrumAnalyzer an(n); an.setSampleRate(10e6); an.setSharp(on); SpectrumFrame f;
            const double c0 = cpu();
            for (int i = 0; i < 90; i++) { an.feed(x.data(), x.size()); an.takeFrame(f); }
            t[on] = std::min(t[on], (cpu() - c0) / (90 * 0.033) * 100);
        }
        printf("cost 10 Msps, %zu bins: %.2f %% of a core without, %.2f %% with, extra %.2f %%\n", n, t[0], t[1], t[1] - t[0]);
    }
    double t[2] = {1e9, 1e9};
    const zoomfft::Plan p = zoomfft::make(10e6, 1e6, 5e3, 1920, 65536);
    for (int rep = 0; rep < 3; rep++) for (int on = 0; on < 2; on++) {
        ZoomSpectrum z; z.configure(p, 10e6); z.setSharp(on); ZoomFrame f;
        const double c0 = cpu();
        for (int i = 0; i < 90; i++) { z.feed(x.data(), x.size()); z.takeFrame(f); }
        t[on] = std::min(t[on], (cpu() - c0) / (90 * 0.033) * 100);
    }
    printf("cost 10 Msps, zoom to 5 kHz: extra %.2f %%\n", t[1] - t[0]);
}

static void run(bool longOnly, size_t total) {
    printf("---- %.2f Msps, %zu bins\n", kFs / 1e6, kLong);
    const size_t step = (size_t)(kFs * 0.033);
    // noise, a strong tone at 20 kHz, a weak one at -30 kHz, 5 ms bursts of a 60 kHz tone every 30 rows at 20 places spread evenly over a row (some fall across two rows, in any row grid)
    std::mt19937 rng(7); dect2::normal_distribution<float> nd(0.f, 0.01f);
    SpectrumAnalyzer plain(kLong), sh(kLong), srt(kShort);
    plain.setSampleRate(kFs); sh.setSampleRate(kFs); srt.setSampleRate(kFs); sh.setSharp(true); srt.setBlocksPerFrame(8);
    Rows L, C, S; bool same = true; uint64_t pos = 0;
    std::vector<cf32> x(step);
    const double weakA = 0.01 * std::sqrt(2.0) * std::sqrt(1.5 * lin(10) / kLong);   // 10 dB over the noise of a long bin
    for (size_t r = 0; r < total; r++) {
        for (size_t i = 0; i < step; i++, pos++) {
            const double t = pos / kFs, w = 2 * M_PI * t;
            cf32 v(nd(rng), nd(rng));
            v += std::polar(0.1f, (float)std::remainder(w * 20e3, 2 * M_PI)); v += std::polar((float)weakA, (float)std::remainder(w * -30e3, 2 * M_PI));
            const double b0 = (std::floor((double)r / 30) * 30 + 15 + 0.05 * std::floor((double)r / 30)) * 0.033;
            if (t >= b0 && t < b0 + 0.005) v += std::polar(0.1f, (float)std::remainder(w * 60e3, 2 * M_PI));
            x[i] = v;
        }
        plain.feed(x.data(), step); sh.feed(x.data(), step); srt.feed(x.data(), step);
        SpectrumFrame a, b, c;
        const bool ga = plain.takeFrame(a), gb = sh.takeFrame(b), gc = srt.takeFrame(c);
        if (ga != gb || (ga && a.dbfs != b.dbfs)) same = false;
        if (!ga || !gb || !gc || r < 20) continue;
        if (b.sharp.empty()) { check(false, "a long transform has a sharp row"); return; }
        std::vector<float> m(b.dbfs.size());
        sharp::apply(b.sharp, b.dbfs.data(), m.size(), m.data());
        L.push_back(a.dbfs); C.push_back(longOnly ? a.dbfs : m); S.push_back(c.dbfs);
    }
    check(same, "the ordinary frames are bit-identical with the sharp row on");
    const double wl = widthHz(L, 20e3), ws = widthHz(S, 20e3), wc = widthHz(C, 20e3);
    printf("steady tone width: long %.1f Hz, short %.1f Hz, combined %.1f Hz\n", wl, ws, wc);
    check(wc <= 1.3 * std::min(wl, ws), "the tone is as thin as with the long transform");
    double tl = 0, ts = 0, tc = 0, dimmest = 1e9; int nb = 0;
    for (size_t from = 10; from + 40 < L.size(); from += 30, nb++) {   // rows 30 to 60, 60 to 90 ... of the signal
        const Burst l = burstLen(L, from, from + 28, 59.7e3, 60.3e3), s = burstLen(S, from, from + 28, 59.7e3, 60.3e3), c = burstLen(C, from, from + 28, 59.7e3, 60.3e3);
        tl += l.ms; ts += s.ms; tc += c.ms; dimmest = std::min(dimmest, c.peakDb - l.peakDb);
    }
    printf("5 ms burst, mean of %d: long %.0f ms, short %.0f ms, combined %.0f ms (a row is 33 ms); peak against the long row, worst %+.1f dB\n", nb, tl / nb, ts / nb, tc / nb, dimmest);
    check(tc <= 1.3 * std::min(tl, ts), "the burst is as short as with the short transform");
    check(dimmest > -1.0, "no burst is dimmer than today");
    auto level = [&](const Rows& R, double lo, double hi) { double s = 0; for (auto& r : R) s += bandPow(r, lo, hi); return db(s / R.size() / (bin(hi, kLong) - bin(lo, kLong))); };
    const double d = kFs / kLong;
    const double cl = level(L, -30e3, -30e3 + d) - level(L, -50e3, -40e3), cc = level(C, -30e3, -30e3 + d) - level(C, -50e3, -40e3);
    int worse = 0; for (size_t i = 0; i < L.size(); i++) worse += C[i][bin(-30e3, kLong)] < L[i][bin(-30e3, kLong)] - 1.f;
    printf("weak tone over the noise: today %.2f dB, combined %.2f dB; rows where it lost over 1 dB: %d of %zu; noise moved %+.3f dB\n", cl, cc, worse, L.size(),
           level(C, -50e3, -40e3) - level(L, -50e3, -40e3));
    check(cl - cc <= 1.0, "the weak tone keeps its contrast");
    check(worse * 100 <= (int)L.size(), "in single rows too (99 of 100)");
    check(std::fabs(level(C, -50e3, -40e3) - level(L, -50e3, -40e3)) < 0.3, "white noise keeps its level");
}

int main(int argc, char** argv) {
    const bool longOnly = argc > 1 && !strcmp(argv[1], "--long-only");
    if (argc > 1 && !strcmp(argv[1], "--cost")) { cost(); return 0; }
    run(longOnly, 660);
    kFs = 4.8e6; kLong = size_t(1) << 20; kShort = 16384;   // over 4 Msps: the short transforms back to back
    run(longOnly, 330);
    if (fails) printf("%d FAILED\n", fails); else printf("all passed\n");
    return fails != 0;
}
