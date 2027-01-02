// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The waterfall's long history (app/gfx/wf_history.h): a burst of one row and one column is found at its time and frequency at every level
// of detail, also after a retune and a new sample rate; the memory stays within the limit for a day; the live rows and the store join
// without a gap or a repeated row; looking back stands still while rows are still written, and goes back to live (waterfall.h); the picture shows no made-up level. Prints what a row and a picture cost and how far back 128 MB reach.
#include "gfx/waterfall.h"
#include "gfx/wf_history.h"
#include "gfx/wf_view.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <random>

// every byte the program holds, to check the limit against the truth and not against the store's own count
static size_t held = 0, peak = 0, allocations = 0;
void* operator new(size_t n) {
    char* p = (char*)std::malloc(n + 16);
    if (!p) throw std::bad_alloc();
    *(size_t*)p = n;
    held += n; peak = std::max(peak, held); allocations++;
    return p + 16;
}
void operator delete(void* p) noexcept { if (p) { char* q = (char*)p - 16; held -= *(size_t*)q; std::free(q); } }
void operator delete(void* p, size_t) noexcept { operator delete(p); }

static int fails = 0;
static void check(bool ok, const char* what, double a = 0, double b = 0) {
    if (ok) return;
    if (++fails <= 30) printf("FAIL %s: %g %g\n", what, a, b);
}
static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

static_assert(wfhist::kNominalColumns == plt::WfView::kNominalColumns);
constexpr int kLevels = wfhist::kLevels;
constexpr uint8_t kNoise = 40, kBurst = 200;
struct Burst { long long seq; double t, mhz; };
struct Band { double lo, hi; int cols; };
struct Lut { uint32_t c[256]; Lut() { for (uint32_t i = 0; i < 256; i++) c[i] = 0xFF000000u | i; } };
static const Lut grey;

static void addRow(wfhist::History& h, std::vector<uint8_t>& row, const Band& b, long long seq, double t, double dt, int burstCol = -1) {
    if (row.size() != (size_t)b.cols) row.assign((size_t)b.cols, kNoise);
    if (burstCol >= 0) row[(size_t)burstCol] = kBurst;
    h.add(row.data(), b.cols, b.lo, b.hi, seq, t, dt);
    if (burstCol >= 0) row[(size_t)burstCol] = kNoise;
}

static void bursts() {
    const Band bands[3] = {{99, 101.048, 8192}, {99.7, 101.748, 8192}, {95, 105, 16384}};   // a retune, then a new sample rate
    constexpr int kRows = 6000;
    const double dt = 1.0 / 30;
    wfhist::History h;
    h.setBudget(128);
    std::mt19937 rnd(5);
    std::vector<uint8_t> row;
    std::vector<Burst> all;
    std::vector<int> bandOf;
    for (int s = 0; s < kRows; s++) {
        const int k = s < 2001 ? 0 : s < 4003 ? 1 : 2;
        const Band& b = bands[k];
        int c = -1;
        if (s % 97 == 13 || s == 0 || s == 2000 || s == 2001 || s == 4002 || s == 4003 || s == kRows - 1) {   // the edges of a band too
            c = (int)(rnd() % (unsigned)b.cols);
            all.push_back({s, 1000 + s * dt, b.lo + (c + 0.5) * (b.hi - b.lo) / b.cols});
        }
        bandOf.push_back(k);
        addRow(h, row, b, s, 1000 + s * dt, dt, c);
    }
    check(h.oldest() == 0 && h.end() == kRows, "every row is kept", (double)h.oldest(), (double)h.end());

    // the rows of each level themselves
    for (int l = 0; l < kLevels; l++) {
        long long next = 0; size_t found = 0;
        h.eachRow(l, 0, kRows, [&](const wfhist::Row& r, const uint8_t* lv, int cols) {
            check(r.seq == next, "a level has every row once", l, (double)r.seq);
            next = r.end();
            const Band& b = bands[bandOf[(size_t)r.seq]];
            check(bandOf[(size_t)r.seq] == bandOf[(size_t)r.end() - 1] && r.lo == b.lo && r.hi == b.hi, "a row is of one band, and knows it", l, (double)r.seq);
            check(std::abs(r.t0 - (1000 + r.seq * dt)) < 1e-6 && std::abs(r.t1 - (1000 + (r.end() - 1) * dt)) < 1e-6, "a row knows its time", l, (double)r.seq);
            std::vector<int> want, got;
            for (const Burst& x : all) if (x.seq >= r.seq && x.seq < r.end()) want.push_back((int)((x.mhz - r.lo) / (r.hi - r.lo) * cols));
            for (int c = 0; c < cols; c++) { if (lv[c] == kBurst) got.push_back(c); else if (lv[c] != kNoise) check(false, "no level is made up", l, lv[c]); }
            std::sort(want.begin(), want.end()); want.erase(std::unique(want.begin(), want.end()), want.end());
            check(want == got, "burst in its row and column of the level (level, row)", l, (double)r.seq);
            for (const Burst& x : all) found += x.seq >= r.seq && x.seq < r.end();
        });
        size_t in = 0;
        for (const Burst& x : all) in += x.seq < next;
        check(found == in && next > kRows - wfhist::rowsOf(l), "all bursts are in the level", l, (double)found);
    }
    // the points under the mouse, and time to row and back
    for (const Burst& x : all) {
        check(h.levelAt(x.seq, x.mhz) == kBurst, "levelAt finds the burst", (double)x.seq);
        check(std::abs(h.timeAt((double)x.seq) - x.t) < 1e-6, "timeAt", (double)x.seq, h.timeAt((double)x.seq));
        check(h.rowAt(x.t) == x.seq && h.rowAt(x.t + dt / 2) == x.seq, "rowAt", (double)x.seq, (double)h.rowAt(x.t));
    }
    check(h.levelAt(10, 104) == -1 && h.levelAt(kRows, 100) == -1 && std::isnan(h.timeAt(kRows)), "nothing outside the band and after the end");

    // the picture, from single rows to 1024 in a line, whole and zoomed in
    const Band views[3] = {{95, 105, 1920}, {99.9, 100.5, 700}, {100.2, 100.21, 640}};
    for (long long q = 1; q <= 1024; q *= 2) for (const Band& w : views) {
        wfhist::View v; v.steadyNoise = false;
        v.build(h, 0, kRows, q, w.lo, w.hi, w.cols, grey.c, 1);
        check(v.rows == (kRows - 1) / q + 1, "lines of the picture", (double)q, v.rows);
        const double pw = (w.hi - w.lo) / w.cols;
        std::vector<char> seen(all.size(), 0);
        for (int i = 0; i < v.rows; i++) for (int x = 0; x < v.cols; x++) {
            const int p = (int)(v.px[(size_t)i * (size_t)v.cols + (size_t)x] & 255);
            if (p == kNoise || p == 0) continue;
            check(p == kBurst, "no level is made up in the picture", (double)q, p);
            bool mine = false;
            for (size_t n = 0; n < all.size(); n++) {
                if (all[n].seq / q != v.top - i) continue;
                const Band& b = bands[bandOf[(size_t)all[n].seq]];
                if (std::abs(w.lo + (x + 0.5) * pw - all[n].mhz) <= (b.hi - b.lo) / wfhist::kMinCols + pw) { mine = true; seen[n] = 1; }
            }
            check(mine, "a lit pixel is a burst at its time and frequency (rows a line, line)", (double)q, (double)(v.top - i));
        }
        for (size_t n = 0; n < all.size(); n++) {   // (a column wider than the view's edge is a matter of its centre)
            const bool inside = all[n].mhz > w.lo + 0.003 && all[n].mhz < w.hi - 0.003;
            if (inside) check(seen[n], "burst in the picture (rows a line, row)", (double)q, (double)all[n].seq);
        }
    }
}

// the picture as rows come: only what is new is worked out, and it is the same as one made at once
static void rolling() {
    std::mt19937 rnd(9);
    for (const bool low : {false, true}) {
        wfhist::History h; h.setBudget(8);
        wfhist::View kept; kept.steadyNoise = false; kept.lowPass = low;
        std::vector<uint8_t> row;
        long long s = 0;
        int most = 0;
        for (int step = 0; step < 300; step++) {
            for (int i = (int)(rnd() % 9); i >= 0; i--, s++) addRow(h, row, {100, 102, 8192}, s, s / 30.0, 1.0 / 30, (int)(rnd() % 8192));
            const long long a = std::max(0LL, h.end() - 800);
            kept.build(h, a, h.end(), 4, 100.5, 101.5, 300, grey.c, 1);
            if (step) most = std::max(most, kept.madeLines);
            wfhist::View once; once.steadyNoise = false; once.lowPass = low;
            once.build(h, a, h.end(), 4, 100.5, 101.5, 300, grey.c, 1);
            check(once.px == kept.px, "the rolling picture is the picture", step, low);
        }
        check(most <= 8, "only the new lines are made", most);
        check(!kept.build(h, std::max(0LL, h.end() - 800), h.end(), 4, 100.5, 101.5, 300, grey.c, 1), "nothing new, nothing made");
        h.clear(); s = h.end();
        for (int i = 0; i < 2000; i++, s++) addRow(h, row, {100, 102, 8192}, s, 100 + s / 30.0, 1.0 / 30);
        kept.build(h, 1200, 2000, 4, 100.5, 101.5, 300, grey.c, 1);
        check(kept.madeLines == 200 && (kept.px[5000] & 255) == kNoise, "after a clear everything is made again", kept.madeLines);
    }
}

// every live row exactly once: in the parts of any span, and across the join with the live ring
static void joins() {
    std::mt19937 rnd(3);
    for (const int mb : {1, 2, 6}) for (const bool hop : {false, true}) {
        wfhist::History h; h.setBudget(mb);
        std::vector<uint8_t> row;
        long long s = 0;
        Band b{100, 102, 8192};
        for (int round = 0; round < 60; round++) {
            for (int i = 0; i < 700 + (int)(rnd() % 300); i++, s++) {
                if (rnd() % (hop ? 7 : 1500) == 0) { b.lo += 0.5; b.hi += 0.5; }
                if (rnd() % 20000 == 0) b.cols = b.cols == 8192 ? 32768 : 8192;
                addRow(h, row, b, s, s / 30.0, 1.0 / 30);
            }
            auto covered = [&](long long a, long long e, int want) {
                auto p = h.parts(a, e, want);
                std::sort(p.begin(), p.end(), [](auto& x, auto& y) { return x.a < y.a; });
                long long at = std::max(a, h.oldest());
                for (auto& x : p) {
                    check(x.a == at, "the parts have no gap and no overlap", (double)x.a, (double)at);
                    long long in = x.a; bool whole = true;
                    h.eachRow(x.level, x.a, x.b, [&](const wfhist::Row& r, const uint8_t*, int) {
                        check(r.seq <= in && r.end() > in, "a part has all its rows", (double)r.seq, (double)in);
                        whole = whole && (r.seq >= x.a || x.a == a) && (r.end() <= x.b || x.b == e);
                        in = std::min(r.end(), x.b);
                    });
                    check(in == x.b, "a part has its last row", (double)in, (double)x.b);
                    if (!hop) check(whole, "no row is cut between two parts", (double)x.a, (double)x.b);
                    at = x.b;
                }
                check(at == std::min(e, h.end()) || at >= e, "the parts reach the end", (double)at, (double)e);
            };
            for (int l = 0; l < kLevels; l++) {
                covered(0, h.end(), l);
                const long long a = (long long)(rnd() % (unsigned)h.end());
                covered(a, std::min(h.end(), a + 1 + (long long)(rnd() % 5000)), l);
            }
            for (long long q = 1; q <= 1024; q *= 2) {
                const long long live = h.end() - std::min<long long>(h.end(), 1 + rnd() % 512), j = h.join(live, q);   // the ring may be part full
                check(j >= live && j % q == 0, "the join is on a line and the ring has all after it", (double)j, (double)live);
                if (j > h.end()) continue;   // no whole line is left to the ring: the store shows them all
                covered(0, j, wfhist::History::levelFor(q));
                for (const auto& p : h.parts(h.oldest(), j, wfhist::History::levelFor(q)))
                    h.eachRow(p.level, p.a, p.b, [&](const wfhist::Row& r, const uint8_t*, int) { check(r.end() <= j, "no row on both sides of the join", (double)r.end(), (double)j); });
            }
        }
    }
}

static void day() {
    const size_t before = held;
    peak = held;
    {
        std::vector<uint8_t> row((size_t)65536, kNoise);
        const size_t own = held - before;
        wfhist::History h;
        int mb = 16;
        h.setBudget(mb);
        const double dt = 1.0 / 30, t0 = 1.8e9;
        double shift = 0, worst = 0;
        std::vector<Burst> all;
        std::mt19937 rnd(1);
        constexpr long long kDay = 24LL * 3600 * 30;
        auto limit = [&] { worst = std::max(worst, (double)(peak - before - own) / (double)((size_t)mb << 20)); check(h.bytes() <= (size_t)mb << 20, "its own count", (double)h.bytes()); };
        for (long long s = 0; s < kDay; s++) {
            const double t = t0 + s * dt + shift;
            const long long minute = s / 1800;
            const bool wide = minute == 5 * 60 || minute == 17 * 60;   // a minute of a wide band
            const double lo = 100 + (double)(minute / 37);
            Band b{lo, lo + (wide ? 10.0 : 2.048), wide ? 65536 : 8192};
            if (s == 9LL * 3600 * 30) shift = 600;                      // ten minutes without rows
            if (s == 20LL * 3600 * 30) { limit(); mb = 8; h.setBudget(mb); peak = held; }
            int c = -1;
            if (s % 9001 == 0) { c = (int)(rnd() % (unsigned)b.cols); all.push_back({s, t, b.lo + (c + 0.5) * (b.hi - b.lo) / b.cols}); }
            if (c >= 0) row[(size_t)c] = kBurst;
            h.add(row.data(), b.cols, b.lo, b.hi, s, t, dt);
            if (c >= 0) row[(size_t)c] = kNoise;
        }
        limit();
        check(worst <= 1, "a day stays within the limit", worst);
        size_t n = 0;
        for (const Burst& x : all) if (x.seq >= h.oldest()) {
            n++;
            check(h.levelAt(x.seq, x.mhz) == kBurst, "an old burst is still there", (double)x.seq);
            const double at = h.timeAt((double)x.seq);
            check(std::abs(at - x.t) < 0.01 && std::abs((double)(h.rowAt(x.t) - x.seq)) <= 1, "at its time", at - x.t, (double)(h.rowAt(x.t) - x.seq));
        }
        check(n > 5, "bursts of long ago were looked at", (double)n);
        printf("a day of rows (30 a second, 8192 columns): at most %.1f %% of the limit held, %.1f h kept in %d MB\n", 100 * worst, (double)(h.end() - h.oldest()) * dt / 3600, mb);
        h.setBudget(0);
        check(h.bytes() == 0 && held - before <= own + 8 * sizeof(Burst) * all.size() + 65536, "off gives it all back", (double)(held - before - own));
    }
    // off: nothing at all is allocated
    std::vector<uint8_t> row((size_t)8192, kNoise);
    wfhist::History off;
    const size_t a = allocations;
    for (int s = 0; s < 1000; s++) off.add(row.data(), 8192, 100, 102, s, s, 1);
    off.setBudget(0);
    check(allocations == a && off.bytes() == 0 && off.end() == 0, "off allocates nothing", (double)(allocations - a));
}

// Noise rows as the radio makes them: one transform each, so the levels spread as they do on the air
static std::vector<std::vector<uint8_t>> noiseRows(int cols, int n) {
    std::mt19937 rnd(7);
    std::exponential_distribution<float> power(1.f);
    std::vector<std::vector<uint8_t>> rows((size_t)n, std::vector<uint8_t>((size_t)cols));
    for (auto& r : rows) for (uint8_t& v : r) v = (uint8_t)std::clamp(90 + 10 * std::log10(power(rnd) + 1e-9) * 255 / 55, 1.0, 255.0);
    return rows;
}
static void steadyNoise() {
    const auto a = noiseRows(8192, 64), b = noiseRows(32768, 64);
    wfhist::History h; h.setBudget(64);
    long long s = 0;
    for (; s < 2048; s++) h.add(a[(size_t)(s * 7 % 64)].data(), 8192, 99, 101, s, s / 30.0, 1.0 / 30);
    for (; s < 4096; s++) h.add(b[(size_t)(s * 7 % 64)].data(), 32768, 96, 104, s, s / 30.0, 1.0 / 30);   // a wider band: finer columns behind a pixel
    int least = 255, most = 0;
    for (const long long q : {1, 4, 16, 64}) for (const double half : {1.0, 0.1}) {
        wfhist::View v;
        v.build(h, 0, 4096, q, 100 - half, 100 + half, 800, grey.c, 1);
        for (const int part : {0, 1}) {
            std::vector<uint8_t> px;
            for (int i = v.rows / 2 * part; i < v.rows / 2 * (part + 1); i++) for (int x = 0; x < 800; x++) px.push_back((uint8_t)(v.px[(size_t)i * 800 + (size_t)x] & 255));
            std::nth_element(px.begin(), px.begin() + (long)px.size() / 2, px.end());
            least = std::min(least, (int)px[px.size() / 2]); most = std::max(most, (int)px[px.size() / 2]);
        }
    }
    check(most - least <= 4, "the noise has one colour at every zoom and sample rate", least, most);
}

// Looking back in the app's own waterfall
static void lookBack() {
    Waterfall w;
    w.setHistory(32);
    check(!w.lookBack(), "nothing to look back to before the first row");
    std::vector<float> frame(8192, -90.f);
    const double c = 100, fs = 2.4;
    auto rows = [&](int n, int burstAt = -1) {
        for (int i = 0; i < n; i++) {
            w.follow(c, fs);
            if (i == burstAt) frame[1000] = -40.f;
            w.offerFast(frame.data(), frame.size(), (n - 1 - i) / 30.0);
            frame[1000] = -90.f;
        }
    };
    const double mhz = specaxis::imageLo(c, fs, 8192) + 1000.5 * fs / 8192;
    rows(700, 50);   // the live rows have lost the burst
    check(w.rows == 700 && w.hist.end() == 700 && w.hist.oldest() == 0, "every row written is in the long history", (double)w.hist.end());
    check(w.hist.levelAt(50, mhz) > 200 && w.hist.levelAt(49, mhz) < 100 && w.hist.levelAt(50, mhz + 0.01) < 100, "a burst is at its row and frequency", w.hist.levelAt(50, mhz));
    check(std::abs(w.hist.timeAt(699) - w.hist.timeAt(99) - 20) < 0.1, "a batch of rows has its times spread", w.hist.timeAt(699) - w.hist.timeAt(99));
    check(w.slide(0.25) == 0.25, "live: the picture slides as before");

    check(w.lookBack(0.25) && w.back, "looking back");
    check(w.slide(0.25) == 0.25, "no jump when the look back starts", w.slide(0.25));
    const double yBurst = 50 - w.backY0, y0 = w.backY0;
    check(w.backOldest() == -w.backY0 && w.backNewest() == 0, "the y limits reach the oldest row", w.backOldest(), w.backNewest());
    rows(300);
    check(w.rows == 1000 && w.hist.end() == 1000, "new rows are written while looking back", (double)w.rows, (double)w.hist.end());
    w.lookBack(0.9);   // already there: nothing moves
    check(w.backY0 == y0, "the picture stands still", w.backY0, y0);
    // the row drawn at y = 0 before is still there: the newest row's top is at -slide
    check(-w.slide(0.5) == 1000 - y0 && w.hist.levelAt((long long)std::floor(yBurst + w.backY0), mhz) > 200, "the rows keep their places as new ones come", w.slide(0.5));
    check(w.backNewest() == 1000 - y0, "the y limits grow with the new rows", w.backNewest());
    w.paused = true; rows(10);
    check(w.rows == 1000, "pause still stops the rows"); w.paused = false;
    w.goLive();
    check(!w.back && w.slide(0.5) == 0.5, "back to live", w.slide(0.5));
    check(w.lookBack(0) && w.backY0 == 1000, "a new look back starts at the newest row", w.backY0);

    w.follow(c + 0.3, fs); w.offerFast(frame.data(), frame.size());
    const double lo = specaxis::imageLo(c + 0.3, fs, 8192);
    check(w.hist.levelAt(1000, lo + 0.0001) >= 0 && w.hist.levelAt(1000, lo - 0.001) < 0 && w.hist.levelAt(50, mhz) > 200, "after a retune old and new rows are at their own frequencies");

    w.setHistory(0);
    check(!w.back && !w.hist.on() && !w.lookBack() && w.slide(0.5) == 0.5, "without memory there is no look back, and one ends");
    rows(5);
    check(w.rows == 1006 && w.hist.end() == 0, "and nothing is kept", (double)w.hist.end());
}
static void ticks() {
    wfhist::History h; h.setBudget(32);
    std::vector<uint8_t> row;
    const Band b{99, 101, 8192};
    for (int s = 0; s < 6000; s++) addRow(h, row, b, s, 1000.5 + s / 30.0 + (s >= 3000 ? 500 : 0), 1 / 30.0);   // a pause in the middle
    const auto one = wfhist::timeTicks(h, 0, 2999, 10);
    check(one.size() >= 5 && one.size() <= 11, "the number of time labels", (double)one.size());
    for (const auto& [r, t] : one) check(std::fmod(t, 10) == 0 && std::abs(h.timeAt(r) - t) < 0.2, "a label is at the row of its time", r, t);
    const auto all = wfhist::timeTicks(h, 0, 6000, 10);
    check(all.size() >= 2, "labels on both sides of a pause", (double)all.size());
    for (const auto& [r, t] : all) check(std::abs(h.timeAt(r) - t) <= 60, "no label in a pause", r, t);
    check(wfhist::timeTicks(h, 10, 10, 10).empty() && wfhist::timeTicks(wfhist::History(), 0, 100, 10).empty(), "no rows, no labels");
}

static void figures() {
    for (const int mb : {128, 1024}) for (const int cols : {8192, 32768, 65536}) {
        const auto rows = noiseRows(cols, 16);
        wfhist::History h; h.setBudget(mb);
        const double span = cols == 65536 ? 10 : 2.4;
        long long s = 0;
        for (; s < 4096; s++) h.add(rows[(size_t)s % 16].data(), cols, 100, 100 + span, s, s / 60.0, 1.0 / 60);   // the memory is there
        const double t = now();
        for (; s < 8192; s++) h.add(rows[(size_t)s % 16].data(), cols, 100, 100 + span, s, s / 60.0, 1.0 / 60);
        const double one = (now() - t) / 4096;
        printf("%4d MB, %5d columns: a row %.1f us, %.2f %% of a core at 60 a second; a 1920 x 600 picture", mb, cols, one * 1e6, one * 60 * 100);
        for (const long long q : {1, 2, 4, 8}) {
            double best = 1e9;
            for (int k = 0; k < 5; k++) { wfhist::View v; const double u = now(); v.build(h, s - 600 * q, s, q, 100, 100 + span, 1920, grey.c, k); best = std::min(best, now() - u); }
            printf(" %.2f ms (%lld rows a line)", best * 1e3, q);
        }
        printf("\n");
    }
    printf("how far back each level reaches in 128 MB:\n");
    for (const int cols : {32768, 65536}) for (const int rate : {30, 60}) {
        std::vector<uint8_t> row;
        wfhist::History h; h.setBudget(128);
        addRow(h, row, {100, 102.4, cols}, 0, 0, 1.0 / rate);
        printf("  %5d columns, %d rows a second:", cols, rate);
        for (int l = 0; l < kLevels; l++) printf("  %lld: %.1f min (%d col)", wfhist::rowsOf(l), h.seconds(l) / 60, h.cols(l));
        printf("\n");
    }
}

int main() {
    const auto timed = [](const char* what, void (*fn)()) { const double t = now(); fn(); printf("[%s %.1f s]\n", what, now() - t); };
    timed("bursts", bursts); timed("rolling", rolling); timed("joins", joins); timed("day", day); timed("noise", steadyNoise); timed("look back", lookBack); timed("labels", ticks); timed("figures", figures);
    if (fails) { printf("%d checks FAILED\n", fails); return 1; }
    printf("wf_history: all passed\n");
    return 0;
}
