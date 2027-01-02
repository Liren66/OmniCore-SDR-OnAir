// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The signal density behind the spectrum's trace (app/gfx/density.h): a burst in one frame of twenty stays visible at its level and frequency, a
// weak carrier under strong bursts keeps its own band, the decay goes by time and not by frames, and a pan, a retune, a zoom, a moved dB
// range, a resize and a pause leave no hit where none was. Prints the cost of a frame. With a file name: also writes a picture (PNG).
#include "gfx/density.h"
#include "gfx/colormap.h"
#include "gfx/gfx.h"
#include "gfx/spec_pipe.h"
#include <cstdio>
#include <ctime>
#include <random>
#include <vector>

static int fails = 0;
static void check(bool ok, const char* w) { if (!ok) { printf("FAIL: %s\n", w); fails++; } }

namespace {
using density::Density;
constexpr int kN = 8192;
constexpr float kNone = -300.f;   // under every range: no hit

struct Sig { double mhz; float db; };

// A radio at centre c, fs wide, with single-bin signals and nothing else
struct Radio {
    double c = 100, fs = 10; int n = kN;
    double dx() const { return fs / n; }
    double x0() const { return c - fs / 2; }
    std::vector<float> frame(const std::vector<Sig>& s) const {
        std::vector<float> y((size_t)n, kNone);
        for (const Sig& g : s) { const long i = std::lround((g.mhz - x0()) / dx()); if (i >= 0 && i < n) y[(size_t)i] = g.db; }
        return y;
    }
};
void feed(Density& d, const Radio& r, const std::vector<Sig>& s, double t, float sec = 1.5f, bool paused = false) {
    const std::vector<float> y = r.frame(s);
    d.feed(y.data(), y.size(), r.x0(), r.dx(), 0.f, r.c, sec, paused, t);
}
std::vector<uint32_t> lut() { std::vector<uint32_t> l(256); for (int i = 0; i < 256; i++) l[(size_t)i] = cmap::color(cmap::NavyHeat, i / 255.f); return l; }
int colAt(const Density& d, double mhz) { return (int)std::floor((mhz - d.loMhz()) / d.colMhz); }
int rowAt(const Density& d, double db) { return (int)std::floor((db - d.rowLoDb(0)) / d.rowDb); }
int gLut = 0;
void draw(Density& d) { static const std::vector<uint32_t> l = lut(); int a, b; d.render(l.data(), ++gLut, a, b); }
bool shown(const Density& d, double mhz, double db) {   // the cell there (one column either way: a bin's centre may round to the next)
    const int r = rowAt(d, db), c = colAt(d, mhz);
    for (int i = c - 1; i <= c + 1; i++) if (r >= 0 && r < density::kRows && i >= 0 && i < d.cols && d.px[(size_t)r * d.cols + i]) return true;
    return false;
}
double shareAt(const Density& d, double mhz, double db) {   // the same columns
    double m = 0; const int c = colAt(d, mhz);
    for (int i = c - 1; i <= c + 1; i++) if (i >= 0 && i < d.cols) m = std::max(m, d.share(rowAt(d, db), i));
    return m;
}
int cellsShown(const Density& d) { int n = 0; for (uint32_t p : d.px) n += p != 0; return n; }
// cells that show although none of these signals was there (their column and row, one column and no row either way)
int strays(const Density& d, const std::vector<Sig>& s) {
    int n = 0;
    for (int r = 0; r < density::kRows; r++) for (int c = 0; c < d.cols; c++) {
        if (!d.px[(size_t)r * d.cols + c]) continue;
        bool ok = false;
        for (const Sig& g : s) ok = ok || (rowAt(d, g.db) == r && std::abs(colAt(d, g.mhz) - c) <= 1);
        n += !ok;
    }
    return n;
}
double secs() { return (double)std::clock() / CLOCKS_PER_SEC; }
}

// The steep side of a wide signal is one line from the floor to its top, with no level left out; noise is not joined up.
static void slopes() {
    Radio r; Density d;
    std::vector<float> y((size_t)r.n), z((size_t)r.n);
    std::mt19937 g(5); std::normal_distribution<float> nd(0, 4);
    for (int i = 0; i < r.n; i++) {
        const double off = std::fabs((r.x0() + i * r.dx() - 100) / 0.5);
        y[(size_t)i] = (float)std::max(-90.0, -20.0 - 40 * off * off);
        z[(size_t)i] = -90 + nd(g);
    }
    for (int i = 0; i < 30; i++) { const double t = i / 30.0; d.request(95, 105, 1000, -110, 0, t); d.feed(y.data(), y.size(), r.x0(), r.dx(), 0.f, r.c, 1.5f, false, t); }
    draw(d);
    int gaps = 0;
    for (int row = rowAt(d, -85); row < rowAt(d, -24); row++) {
        bool left = false, right = false;
        for (int c = 0; c < d.cols; c++) if (d.px[(size_t)row * d.cols + c]) (c < colAt(d, 100) ? left : right) = true;
        gaps += !left + !right;
    }
    check(gaps == 0, "the side of a signal is a line without holes");
    Density n; size_t cells = 0;
    for (int i = 0; i < 2; i++) { n.request(95, 105, 1000, -110, 0, i / 30.0); n.feed(z.data(), z.size(), r.x0(), r.dx(), 0.f, r.c, 1.5f, false, i / 30.0); }
    draw(n); cells = (size_t)cellsShown(n);
    check(cells < 2600, "noise stays single hits");
    printf("slopes: %d levels missing, noise fills %zu cells in 1000 columns\n", gaps, cells);
}

static void bursts() {
    Radio r; Density d;
    const Sig burst{102.5, -43.2f}, steady{98, -70.1f};
    bool always = true;
    for (int i = 0; i < 200; i++) {
        const double t = i / 30.0;
        d.request(95, 105, 1500, -110, -30, t);
        feed(d, r, i % 20 == 7 ? std::vector<Sig>{steady, burst} : std::vector<Sig>{steady}, t);
        draw(d);
        if (i >= 7) always = always && shown(d, burst.mhz, burst.db);
        if (strays(d, {steady, burst})) { check(false, "a burst: nothing but the two signals shows"); break; }
    }
    check(always, "a burst in 1 of 20 frames stays visible between its frames");
    check(std::fabs(shareAt(d, steady.mhz, steady.db) - 1) < 0.02, "a level that is always there: share 1");
    // a single hit stays for the set time, then goes; and the picture is empty (transparent) again
    for (float sec : {0.2f, 1.5f, 10.f}) {
        Density e; double gone = -1;
        for (int i = 0; i < 400 && gone < 0; i++) {
            const double t = i / 30.0;
            e.request(95, 105, 1500, -110, -30, t);
            feed(e, r, i == 5 ? std::vector<Sig>{burst} : std::vector<Sig>{}, t, sec);
            draw(e);
            if (i > 5 && !shown(e, burst.mhz, burst.db)) gone = t - 5 / 30.0;
        }
        check(gone > 0 && std::fabs(gone - sec) < 0.05 + 0.05 * sec, "a single hit stays for the set time");
        check(cellsShown(e) == 0, "after it: nothing shows, every cell transparent");
    }
}

static void weakUnderStrong() {
    std::mt19937 rng(5);
    std::normal_distribution<float> g(0, 1.5f);
    std::uniform_real_distribution<float> u(0, 1);
    Radio r; r.n = 1000;   // a bin a column
    Density d;
    const double f = 101.234;
    const float weak = -82;
    for (int i = 0; i < 300; i++) {   // strong noise over 2 MHz in 60 % of the frames, a steady weak carrier inside it
        const double t = i / 30.0;
        std::vector<float> y((size_t)r.n);
        const bool strong = u(rng) < 0.6f;
        for (int k = 0; k < r.n; k++) {
            const double x = r.x0() + k * r.dx();
            y[(size_t)k] = (strong && std::fabs(x - f) < 1 ? -50.f : -100.f) + g(rng);
        }
        const long k = std::lround((f - r.x0()) / r.dx());
        if (!strong) y[(size_t)k] = weak;
        d.request(95, 105, r.n, -110, -30, t);
        d.feed(y.data(), y.size(), r.x0(), r.dx(), 0, r.c, 1.5f, false, t);
    }
    draw(d);
    const int c = colAt(d, f);
    auto band = [&](int col, float lo, float hi) { double s = 0; for (int q = rowAt(d, lo); q <= rowAt(d, hi); q++) s += d.share(q, col); return s; };
    const double strong = band(c, -60, -40), own = band(c, -83, -81), between = band(c, -78, -62), beside = band(c + 20, -90, -70);
    printf("weak under strong: strong band %.2f, weak band %.2f, between %.3f, beside the carrier %.3f\n", strong, own, between, beside);
    check(strong > 0.35 && own > 0.15 && between < 1e-6 && beside < 1e-6 && std::fabs(strong + own - 1) < 0.02, "a weak carrier under intermittent strong noise shows its own band");
}

static double shareAfter(double fps, double sec, double onSec, double offSec, double jitter) {
    Radio r; Density d;
    std::mt19937 rng(9); std::uniform_real_distribution<double> u(-jitter, jitter);
    double t = 0;
    for (int i = 0;; i++) {
        t = (i + 1) / fps + u(rng) / fps;
        if (t > onSec + offSec + 1e-6) break;
        d.request(95, 105, 1500, -110, -30, t);
        if (i == 0) d.lastT = 0;
        feed(d, r, t <= onSec + 1e-6 ? std::vector<Sig>{{101, -60}} : std::vector<Sig>{}, t, (float)sec);
    }
    return shareAt(d, 101, -60) * std::exp(-(onSec + offSec - d.lastT) / d.tau);   // at the same moment
}
static void frameRates() {
    bool same = true;
    for (double sec : {0.2, 1.5, 10.0}) for (double on : {0.2, 1.0, 3.0}) for (double off : {0.0, 0.1, 0.5}) {
        const double a = shareAfter(30, sec, on, off, 0), b = shareAfter(60, sec, on, off, 0), c = shareAfter(15, sec, on, off, 0);
        if (std::fabs(a / b - 1) > 0.05 || std::fabs(c / b - 1) > 0.05) { same = false; printf("  %.1f s, on %.1f s, off %.1f s: 15/30/60 fps %.4f %.4f %.4f\n", sec, on, off, c, a, b); }
    }
    printf("30 / 60 frames a second, 1 s on and 0.5 s off: %.4f / %.4f\n", shareAfter(30, 1.5, 1, 0.5, 0), shareAfter(60, 1.5, 1, 0.5, 0));
    check(same, "the same share at 15, 30 and 60 frames a second (within 5 %)");
}

static void moves() {
    const std::vector<Sig> s = {{98.3, -51.3f}, {100.02, -77.7f}, {101.9, -95.2f}, {103.6, -60.4f}};
    auto settled = [&](Density& d, Radio& r, double& t, int frames, double lo, double hi, int px, double a, double b) {
        for (int i = 0; i < frames; i++) { t += 1 / 30.0; d.request(lo, hi, px, a, b, t); feed(d, r, s, t); }
        draw(d);
    };
    auto all = [&](const Density& d) { for (const Sig& g : s) if (g.mhz > d.loMhz() && g.mhz < d.hiMhz() && !shown(d, g.mhz, g.db)) return false; return true; };
    {   // pan by parts of a pixel and by many, both ways; the hits move along (they are not collected again)
        Radio r; Density d; double t = 0;
        settled(d, r, t, 60, 96, 104, 1500, -110, -30);
        double lo = 96; bool ok = true, kept = true;
        std::mt19937 rng(3); std::uniform_real_distribution<double> u(-0.02, 0.02);
        for (int i = 0; i < 300; i++) {
            t += 1 / 30.0; lo += i % 40 == 0 ? u(rng) * 20 : u(rng); lo = std::min(97.0, std::max(95.0, lo));
            d.request(lo, lo + 8, 1500, -110, -30, t); feed(d, r, s, t); draw(d);
            ok = ok && strays(d, s) == 0; kept = kept && all(d);
        }
        check(ok && kept, "pan: every hit stays under its frequency");
        // nothing on the air any more: what shows was moved, and still under its frequency
        for (int i = 0; i < 12; i++) { t += 1 / 30.0; lo += 0.0123; d.request(lo, lo + 8, 1500, -110, -30, t); feed(d, r, {}, t); }
        draw(d);
        check(all(d) && strays(d, s) == 0, "pan: old hits move along");
    }
    {   // retune: the view goes along or stays; the first frames after it are still from the old frequency
        for (bool viewMoves : {false, true}) {   // (one signal comes into the moved view: it shows a little later)
            Radio r; Density d; double t = 0;
            settled(d, r, t, 60, 97, 103, 1500, -110, -30);
            Radio old = r; r.c = 100.7;
            const double lo = viewMoves ? 97.7 : 97.0;
            for (int i = 0; i < 40; i++) {
                t += 1 / 30.0; d.request(lo, lo + 6, 1500, -110, -30, t);
                const std::vector<float> y = i < 3 ? old.frame(s) : r.frame(s);
                d.feed(y.data(), y.size(), r.x0(), r.dx(), 0, r.c, 1.5f, false, t);
                draw(d);
                if (strays(d, s) || (i >= 6 && !all(d)) || !shown(d, s[1].mhz, s[1].db)) { check(false, "retune: every hit under its frequency, also with late frames"); break; }
            }
        }
        Radio r; Density d; double t = 0;   // to another band: nothing of the old one
        settled(d, r, t, 60, 95, 105, 1500, -110, -30);
        r.c = 433;
        for (int i = 0; i < 10; i++) { t += 1 / 30.0; d.request(428, 438, 1500, -110, -30, t); feed(d, r, {{434, -66}}, t); }
        draw(d);
        check(shown(d, 434, -66) && strays(d, {{434, -66}}) == 0, "retune to another band: nothing of the old one");
    }
    {   // zoom in and out, with the zoom spectrum's own bins when in; resize; other dB ranges
        Radio r; Density d; double t = 0;
        settled(d, r, t, 60, 95, 105, 1500, -110, -30);
        Radio z; z.c = 100; z.fs = 1.25; z.n = 16384;   // the zoom transform's bins
        for (int i = 0; i < 20; i++) { t += 1 / 30.0; d.request(99.5, 100.5, 1500, -110, -30, t); const auto y = z.frame({s[1]}); d.feed(y.data(), y.size(), z.x0(), z.dx(), 0, 100, 1.5f, false, t); }
        draw(d);
        check(shown(d, s[1].mhz, s[1].db) && strays(d, {s[1]}) == 0, "zoom in: only the signal in view, at its place");
        settled(d, r, t, 5, 95.2, 104.8, 1500, -110, -30);
        check(all(d) && strays(d, s) == 0, "zoom out: at their places");
        settled(d, r, t, 5, 95.2, 104.8, 911, -110, -30);
        check(d.cols == 912 && all(d) && strays(d, s) == 0, "resize: at their places");
        settled(d, r, t, 5, 95.2, 104.8, 9000, -110, -30);
        check(d.cols == density::kMaxCols && all(d) && strays(d, s) == 0, "a very wide plot: 4096 columns at most");
        settled(d, r, t, 5, 95.2, 104.8, 1500, -110, -30);
        bool ok = true;
        for (int i = 0; i < 60; i++) {   // the range follows the floor in half-dB steps, or is dragged by odd amounts
            const double o = i < 30 ? 0.5 * i : 15 - 1.37 * (i - 30);
            t += 1 / 30.0; d.request(95.2, 104.8, 1500, -110 + o, -30 + o, t); feed(d, r, s, t); draw(d);
            ok = ok && strays(d, s) == 0;
            for (const Sig& g : s) if (g.db > -110 + o + 1 && g.db < -30 + o - 1) ok = ok && shown(d, g.mhz, g.db);
        }
        check(ok, "a moved dB range: every hit keeps its level");
        for (int i = 0; i < 40; i++) {   // another span
            t += 1 / 30.0; d.request(95.2, 104.8, 1500, -110 - i, -30 + i / 2.0, t); feed(d, r, s, t); draw(d);
            ok = ok && strays(d, s) == 0 && all(d) && rowAt(d, -30 + i / 2.0) <= density::kRows && (80 + 1.5 * i) / d.rowDb > 100;
        }
        check(ok, "another dB span: every hit at its level, 128 rows or more");
        const auto y = r.frame({{98.3, -41}});   // another level unit: the old levels no longer hold
        t += 1 / 30.0; d.feed(y.data(), y.size(), r.x0(), r.dx(), -10, r.c, 1.5f, false, t); draw(d);
        check(strays(d, {{98.3, -41}}) == 0 && shown(d, 98.3, -41), "another level unit: starts again");
    }
    {   // pause: the picture stands still however long, and goes on from there
        Radio r; Density d; double t = 0;
        settled(d, r, t, 30, 95, 105, 1500, -110, -30);
        const std::vector<uint32_t> was = d.px;
        const double before = shareAt(d, s[0].mhz, s[0].db);
        for (int i = 0; i < 300; i++) { t += 1 / 30.0; d.request(99, 101, 1500, -90, -50, t); feed(d, r, {{99, -40}}, t, 1.5f, true); }
        draw(d);
        check(d.px == was && std::fabs(d.loMhz() - 95) < 0.01, "paused: the same picture, over the same frequencies, also when the view moves");
        t += 1 / 30.0; d.request(95, 105, 1500, -110, -30, t); feed(d, r, {}, t);
        check(std::fabs(shareAt(d, s[0].mhz, s[0].db) / before - std::exp(-1 / 30.0 / d.tau)) < 0.01, "after the pause: goes on from there");
    }
    {   // long runs (the hidden growth of the weights), another decay time on the way, a long gap, edges of the band, junk levels
        Radio r; Density d; double t = 0;
        settled(d, r, t, 3000, 95, 105, 1500, -110, -30);
        check(std::fabs(shareAt(d, s[0].mhz, s[0].db) - 1) < 0.02, "100 s: still share 1");
        t += 1 / 30.0; d.request(95, 105, 1500, -110, -30, t); feed(d, r, s, t, 6.f);
        check(std::fabs(shareAt(d, s[0].mhz, s[0].db) - 1) < 0.02, "another decay time keeps the shares");
        t += 4000; d.request(95, 105, 1500, -110, -30, t); feed(d, r, {{99, -60}}, t); draw(d);
        check(shown(d, 99, -60) && strays(d, {{99, -60}}) == 0, "after a long gap: only the new");
        Density e; std::vector<float> y(kN, -60.f); y[10] = NAN; y[11] = INFINITY; y[12] = -INFINITY;
        e.request(90, 110, 1000, -110, -30, 1); e.feed(y.data(), y.size(), 95, 10.0 / kN, 0, 100, 1.5f, false, 1); draw(e);
        check(!e.px[(size_t)rowAt(e, -60) * e.cols + colAt(e, 94.9)] && !e.px[(size_t)rowAt(e, -60) * e.cols + colAt(e, 105.1)] && shown(e, 95.1, -60) && shown(e, 104.9, -60), "no hits outside the band");
    }
    {   // off: no memory held
        Density d; Radio r; double t = 0;
        settled(d, r, t, 3, 95, 105, 1500, -110, -30);
        d.off();
        check(d.raw.capacity() == 0 && d.px.capacity() == 0 && d.lev.capacity() == 0 && d.hitT.capacity() == 0 && d.cols == 0, "off: the memory is given back");
    }
}

static void cost() {
    std::vector<std::vector<float>> fr(30);
    for (size_t i = 0; i < fr.size(); i++) slook::demoSpectrum(fr[i], 32768, 100, 10, i / 30.0, (uint32_t)i + 1);
    const std::vector<uint32_t> l = lut();
    std::vector<uint32_t> gpu((size_t)density::kMaxCols * density::kRows);
    for (int px : {1920, 3840}) for (bool pan : {false, true}) {
        Density d; double t = 0, best = 1e9;
        for (int run = 0; run < 6; run++) {
            const double c0 = secs();
            const int n = 150;
            for (int i = 0; i < n; i++) {
                t += 1 / 30.0;
                const double lo = 96 + (pan ? 0.02 * std::sin(t) * 40 : 0);
                d.request(lo, lo + 8, px, -110, -30, t);
                d.feed(fr[(size_t)i % fr.size()].data(), 32768, 95, 10.0 / 32768, 0, 100, 1.5f, false, t);
                int a, b;
                if (d.render(l.data(), 1, a, b)) std::memcpy(gpu.data(), d.px.data() + (size_t)a * d.cols, (size_t)(b - a) * d.cols * 4);   // the upload
            }
            best = std::min(best, (secs() - c0) / n);
        }
        printf("cost: %d columns%s, 32768 bins: %.3f ms a frame, %.2f %% of a core at 30 frames a second\n", px, pan ? ", panning" : "", best * 1e3, best * 30 * 100);
        if (px == 1920 && !pan) check(best * 30 < 0.15, "cost within reason (the goal, 1.5 % on an M2, is for the printed figure: test machines differ)");
    }
}

// A picture: a noise floor, stations, a hopping signal, a short burst now and then, a weak carrier under strong bursts, and the averaged trace
static bool picture(const char* path) {
    const int W = 1600, H = 520, n = 16384;
    const double fs = 10, lo = 95, dbLo = -112, dbHi = -32;
    Density d; std::vector<float> y, smooth((size_t)n); std::vector<double> pw;
    std::mt19937 rng(2); std::uniform_real_distribution<double> u(0, 1);
    auto hump = [&](double f, double w, float db) {
        for (int k = 0; k < n; k++) { const double x = (lo + k * fs / n - f) / w; if (std::fabs(x) < 4) y[(size_t)k] = std::max(y[(size_t)k], (float)(db - 12 * x * x + 3 * (u(rng) - 0.5))); }
    };
    double hop = 101;
    for (int i = 0; i < 90; i++) {
        const double t = i / 30.0;
        slook::demoSpectrum(y, n, 100, fs, t, (uint32_t)i + 1);
        if (i % 3 == 0) hop = 100.9 + 0.12 * std::floor(u(rng) * 10);
        hump(hop, 0.02, -58);
        if (i % 20 == 15) hump(104.5, 0.03, -48);                   // 1 frame of 20
        if (u(rng) < 0.5) hump(99.3, 0.22, -45);                    // strong bursts over the block
        for (int k = 0; k < n; k++) { if (i == 0) pw.assign((size_t)n, 0); pw[(size_t)k] += (std::pow(10, y[(size_t)k] / 10) - pw[(size_t)k]) * (i ? 0.34 : 1); smooth[(size_t)k] = (float)(10 * std::log10(pw[(size_t)k])); }
        d.request(lo, lo + fs, W, dbLo, dbHi, t);
        d.feed(y.data(), y.size(), lo, fs / n, 0, 100, 1.5f, false, t);
    }
    draw(d);
    std::vector<uint32_t> img((size_t)W * H, 0xFF14100Eu);
    for (int yy = 0; yy < H; yy++) {
        const int r = rowAt(d, dbHi - (yy + 0.5) * (dbHi - dbLo) / H);
        for (int x = 0; x < W; x++) if (r >= 0 && r < density::kRows) { const uint32_t p = d.px[(size_t)r * d.cols + x]; if (p) img[(size_t)yy * W + x] = p; }
    }
    std::vector<float> tr; slook::decimate(smooth.data(), smooth.size(), lo, fs / n, lo, lo + fs, W, slook::InterpLinear, false, tr);
    int last = -1;
    for (int x = 0; x < W; x++) {
        const int yy = std::min(H - 1, std::max(0, (int)((dbHi - tr[(size_t)x]) / (dbHi - dbLo) * H)));
        for (int q = std::min(yy, last < 0 ? yy : last); q <= std::max(yy, last < 0 ? yy : last); q++) img[(size_t)q * W + x] = 0xFFF0F0F0u;
        last = yy;
    }
    return gfx::writePng(path, (const uint8_t*)img.data(), W, H);
}

int main(int argc, char** argv) {
    slopes();
    bursts(); weakUnderStrong(); frameRates(); moves(); cost();
    if (argc > 1) check(picture(argv[1]), "the picture was written");
    if (fails) { printf("%d FAILED\n", fails); return 1; }
    printf("density: all passed\n");
    return 0;
}
