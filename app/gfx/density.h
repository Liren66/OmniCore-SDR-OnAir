// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The signal density behind the spectrum's trace: how much of the last moments each level was there at each frequency, as colour. A grid of
// frequency columns (one per pixel of the plot) and level rows collects one hit per column from every spectrum frame.
//
// The grid stands on whole columns of the absolute frequency and whole rows of the absolute level (column k is [k, k + 1) * colMhz), so a pan, a
// retune or a moved dB range moves it by whole cells and no hit ever changes its frequency or level. Another zoom, plot width, dB scale or
// bin width starts it again: the old hits would stand at a resolution (and, per bin, a level) the trace no longer has.
//
// A cell is the share of the time its level was there, 0 to 1, with an exponential memory: a frame that stands for dt seconds adds
// 1 - exp(-dt / tau). Two frames of dt / 2 add exactly the same, so the picture does not depend on the frame rate. The decay costs nothing per
// cell: new hits are added heavier by exp(t / tau) instead, and the picture is made with the inverse. Blocks of cells without a hit for so long
// that nothing shows are cleared and skipped.
// Pure (no ImGui, no App): tests/app/test_density.cpp.
#pragma once
#include "spec_look.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace density {

constexpr int kMaxCols = 4096, kRows = 256;   // the picture at most; a view of span S dB uses 128 to 256 rows of a power of two dB
constexpr int kBlock = 64;                    // columns of a block (one row high)
constexpr double kSettleSec = 0.15;           // after a retune: the frames still on their way are from the old frequency

struct Density {
    // ---- what the plot shows (set each frame it is drawn)
    double reqLo = 0, reqHi = 0, reqT = -1;
    float reqDbLo = 0, reqDbHi = 0;
    int reqPx = 0;
    void request(double loMhz, double hiMhz, int px, double dbLo, double dbHi, double now) {
        reqLo = loMhz; reqHi = hiMhz; reqPx = std::min(px, kMaxCols - 1); reqDbLo = (float)dbLo; reqDbHi = (float)dbHi; reqT = now;
    }
    bool wanted(double now) const { return reqT >= 0 && now - reqT < 0.5 && reqPx > 0 && reqHi > reqLo && reqDbHi > reqDbLo; }

    // ---- the grid
    int cols = 0;                     // reqPx + 1: the view starts somewhere inside the first column
    double colMhz = 0, rowDb = 0;     // the size of a cell
    int64_t col0 = 0, row0 = 0;       // the absolute column and row of cell (0, 0); rows count upwards with the level
    std::vector<float> raw;           // kRows x cols, times exp(-(clk - clkRef) / tau): the share of the time
    std::vector<double> hitT;         // per block: the clock at its last hit (< 0: empty)
    std::vector<uint32_t> px;         // the picture (RGBA, 0 where nothing is), rows as in raw
    std::vector<float> lev;           // the frame, a level per column
    double loMhz() const { return (double)col0 * colMhz; }
    double hiMhz() const { return (double)(col0 + cols) * colMhz; }
    double rowLoDb(int r) const { return (double)(row0 + r) * rowDb; }

    double clk = 0, clkRef = 0, tau = 0;   // clk: seconds of spectrum seen (stands still while paused)
    double lastT = -1;                     // when the last frame came
    double centre = NAN, settleT = -1;     // the radio's centre, and until when its frames may be old ones
    double unitDx = 0; float unitOff = 0;  // the bin width and the level unit of the hits
    bool stale = true;                     // the picture is older than the grid
    bool allDirty = true;                  // every row of the picture changed (cleared or moved)

    int blocks() const { return (cols + kBlock - 1) / kBlock; }
    static double tauFor(double sec) { return std::min(10.0, std::max(0.2, sec)) / 3; }
    // the smallest share that shows: what a hit of one frame at 30 a second is after `sec` seconds
    double minShare() const { return (1 - std::exp(-1 / (30 * tau))) * std::exp(-3.0); }
    double share(int r, int c) const { return cols > 0 ? raw[(size_t)r * cols + c] * std::exp(-(clk - clkRef) / tau) : 0; }

    void clear() {
        std::fill(raw.begin(), raw.end(), 0.f); std::fill(hitT.begin(), hitT.end(), -1.0); std::fill(px.begin(), px.end(), 0u);
        clkRef = clk; stale = allDirty = true;
    }
    void off() { if (cols > 0 || reqT >= 0) *this = Density(); }   // gives the memory back

    // The grid under the view asked for: moved by whole cells, or started again when the size of a cell changes
    void place() {
        const double cw = (reqHi - reqLo) / reqPx;
        double q = std::exp2(std::ceil(std::log2((reqDbHi - reqDbLo) / (kRows - 1))));
        const int c = reqPx + 1;
        if (c != cols || q != rowDb || !(std::fabs(cw - colMhz) <= 1e-6 * colMhz)) {
            if (c != cols) {
                cols = c;
                raw.resize((size_t)kRows * cols); px.resize(raw.size()); hitT.resize((size_t)kRows * blocks());
            }
            colMhz = cw; rowDb = q;
            col0 = (int64_t)std::floor(reqLo / colMhz); row0 = (int64_t)std::floor(reqDbLo / rowDb);
            clear();
            return;
        }
        const int64_t nc = (int64_t)std::floor(reqLo / colMhz), nr = (int64_t)std::floor(reqDbLo / rowDb);
        const int64_t dc = col0 - nc, dr = row0 - nr;   // a cell moves right by dc and up by dr
        if (!dc && !dr) return;
        col0 = nc; row0 = nr;
        if (std::llabs(dc) >= cols || std::llabs(dr) >= kRows) { clear(); return; }
        move((int)dc, (int)dr);
    }

    // One spectrum frame: n levels (dB) in bins at x0 + i * dx MHz, the radio centred at centreMhz. off: what the level unit took off (a
    // change starts the grid again). paused: the grid keeps its place and its picture, and the clock stands still.
    void feed(const float* y, size_t n, double x0, double dx, float off, double centreMhz, float sec, bool paused, double now) {
        if (paused) { lastT = now; return; }
        if (!wanted(now) || !y || n < 2 || !(dx > 0)) return;
        const double dt = lastT >= 0 ? std::max(0.0, now - lastT) : 1.0 / 30;
        lastT = now;
        if (tau != tauFor(sec)) { if (tau > 0) rebase(); tau = tauFor(sec); }
        clk += dt;
        if (clk - clkRef > 30 * tau) rebase();   // long before the floats run out
        place();
        if (std::fabs(dx - unitDx) > 1e-9 * dx || off != unitOff) { clear(); unitDx = dx; unitOff = off; }
        stale = true;
        if (centreMhz != centre) { if (std::isfinite(centre)) settleT = now + kSettleSec; centre = centreMhz; }
        if (now < settleT) return;
        if (!slook::decimate(y, n, x0, dx, loMhz(), hiMhz(), cols, slook::InterpLinear, false, lev)) return;
        const float w = (float)((1 - std::exp(-std::min(dt, 0.5) / tau)) * std::exp((clk - clkRef) / tau));
        // the columns the bins reach (decimate repeats the end bins past the band)
        const int c0 = (int)std::max(0.0, std::ceil((x0 - dx * 0.5 - loMhz()) / colMhz - 0.5));
        const int c1 = (int)std::min((double)cols, std::floor((x0 + ((double)n - 0.5) * dx - loMhz()) / colMhz + 0.5));
        const float dbLo = (float)rowLoDb(0), dbHi = (float)rowLoDb(kRows), perDb = (float)(1 / rowDb);
        const int nb = blocks();
        for (int c = c0; c < c1; c++) {
            const float v = lev[(size_t)c];
            if (!(v >= dbLo && v < dbHi)) continue;   // also not a number
            const int r = std::min(kRows - 1, (int)((v - dbLo) * perDb));
            raw[(size_t)r * cols + c] += w;
            hitT[(size_t)r * nb + c / kBlock] = clk;
        }
        // The steep side of a signal: the levels between two neighbours are filled, half to each, so it is a line and not a row of dots. Only
        // where the level goes one way for three steps or more and by 15 dB: the noise goes up and down, and would become a solid band.
        auto fill = [&](int c, int from, int to) {
            for (int r = from; r <= to; r++) { raw[(size_t)r * cols + c] += w; hitT[(size_t)r * nb + c / kBlock] = clk; }
        };
        auto rowAt = [&](int c) { return (int)std::floor((std::min(dbHi + 1.f, std::max(dbLo - 1.f, lev[(size_t)c])) - dbLo) * perDb); };
        auto dir = [&](int c) { return lev[(size_t)c] > lev[(size_t)c - 1] ? 1 : lev[(size_t)c] < lev[(size_t)c - 1] ? -1 : 0; };   // a level that is no number: 0
        for (int c = c0 + 1; c < c1;) {
            const int d = dir(c);
            int e = c + 1;
            while (e < c1 && dir(e) == d) e++;
            if (d != 0 && e - c >= 3 && std::fabs(lev[(size_t)e - 1] - lev[(size_t)c - 1]) >= 15) {
                auto step = [&](int i) { return i < c || i >= e ? 0.f : std::fabs(lev[(size_t)i] - lev[(size_t)i - 1]); };
                for (int i = c; i < e; i++) {
                    if (step(i) > 3 * std::max(step(i - 1), step(i + 1))) continue;   // one jump among small steps: a lone carrier, not a side
                    const int a = rowAt(i - 1), b = rowAt(i), lo = std::min(a, b), hi = std::max(a, b), mid = (lo + hi) / 2;
                    if (hi - lo < 2) continue;
                    const int low = a < b ? i - 1 : i, high = a < b ? i : i - 1;
                    fill(low, std::max(0, lo + 1), std::min(kRows - 1, mid));
                    fill(high, std::max(0, mid + 1), std::min(kRows - 1, hi - 1));
                }
            }
            c = e;
        }
    }

    // The picture from the grid with the colour table lut (the waterfall's). Rows y0 .. y1 - 1 of px changed; false when none did.
    bool render(const uint32_t* lut, int lutGen, int& y0, int& y1) {
        if (cols <= 0 || !(tau > 0) || (!stale && lutGen == builtLut)) return false;
        const double lo = minShare();
        if (lutGen != builtLut || tau != builtTau) { buildColours(lut, lo); builtLut = lutGen; builtTau = tau; }
        stale = false;
        const float k = (float)std::exp(-(clk - clkRef) / tau);
        const int32_t base = std::bit_cast<int32_t>((float)lo);
        const double gone = tau * std::log(1 / lo);   // even a cell that was full is under the smallest share by then
        const int nb = blocks();
        y0 = kRows; y1 = 0;
        for (int r = 0; r < kRows; r++) {
            bool any = false;
            for (int b = 0; b < nb; b++) {
                double& t = hitT[(size_t)r * nb + b];
                if (t < 0) continue;
                any = true;
                const int n = std::min(kBlock, cols - b * kBlock);
                float* g = raw.data() + (size_t)r * cols + b * kBlock;
                uint32_t* p = px.data() + (size_t)r * cols + b * kBlock;
                if (clk - t > gone) { t = -1; std::memset(g, 0, n * sizeof *g); std::memset(p, 0, n * sizeof *p); continue; }
                int32_t ix[kBlock];   // the float's exponent and first 4 mantissa bits: 16 steps per octave of the share, no logarithm needed
                for (int i = 0; i < n; i++) {
                    const int32_t v = ((std::bit_cast<int32_t>(g[i] * k) - base) >> 19) + 1;
                    ix[i] = std::min(kColours - 1, std::max(0, v));
                }
                for (int i = 0; i < n; i++) p[i] = colours[ix[i]];
            }
            if (any) { y0 = std::min(y0, r); y1 = r + 1; }
        }
        if (allDirty) { allDirty = false; y0 = 0; y1 = kRows; }
        return y1 > y0;
    }
    bool rowEmpty(int r) const {
        const int nb = blocks();
        for (int b = 0; b < nb; b++) if (hitT[(size_t)r * nb + b] >= 0) return false;
        return true;
    }

private:
    static constexpr int kColours = 256;
    uint32_t colours[kColours] = {};   // 0: nothing there (transparent)
    int builtLut = -1; double builtTau = 0;

    // The share onto the colour table: its square root, so a level that was there in one frame of twenty is told from one that always is,
    // starting a quarter up the table, where every map stands out from the background
    void buildColours(const uint32_t* lut, double lo) {
        colours[0] = 0;
        for (int i = 1; i < kColours; i++) {
            const double s = std::min(1.0, lo * std::exp2((i - 0.5) / 16));
            colours[i] = lut[(int)std::lround(255 * (0.25 + 0.75 * std::sqrt(s)))] | 0xFF000000u;
        }
    }
    void rebase() {
        const float k = (float)std::exp(-(clk - clkRef) / tau);
        for (float& v : raw) v *= k;
        clkRef = clk;
    }
    template <class T> static void moveRows(std::vector<T>& v, int w, int dc, int dr, T none) {   // cell (r, c) to (r + dr, c + dc)
        const int a = std::max(0, dc), n = w - std::abs(dc);
        for (int i = 0; i < kRows; i++) {
            const int r = dr > 0 ? kRows - 1 - i : i, s = r - dr;   // from the end the rows move to, so none is written before it is read
            T* d = v.data() + (size_t)r * w;
            if (s < 0 || s >= kRows) { std::fill(d, d + w, none); continue; }
            std::memmove(d + a, v.data() + (size_t)s * w + std::max(0, -dc), (size_t)n * sizeof(T));
            std::fill(d, d + a, none); std::fill(d + a + n, d + w, none);
        }
    }
    void move(int dc, int dr) {
        moveRows(raw, cols, dc, dr, 0.f);
        const int nb = blocks();
        moveRows(hitT, nb, 0, dr, -1.0);
        if (dc) {   // a block now holds cells of up to two old ones: the later hit of the two
            std::vector<double> old((size_t)nb);
            for (int r = 0; r < kRows; r++) {
                double* h = hitT.data() + (size_t)r * nb;
                std::copy(h, h + nb, old.begin());
                for (int b = 0; b < nb; b++) {
                    const int s0 = b * kBlock - dc, s1 = std::min(cols, (b + 1) * kBlock) - 1 - dc;
                    double t = -1;
                    for (int c : {s0, s1}) if (c >= 0 && c < cols) t = std::max(t, old[(size_t)(c / kBlock)]);
                    h[b] = t;
                }
            }
        }
        std::fill(px.begin(), px.end(), 0u);
        stale = allDirty = true;
    }
};

}  // namespace density
