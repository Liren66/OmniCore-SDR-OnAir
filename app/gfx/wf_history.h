// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The waterfall's long history. The live ring (waterfall.h) keeps 512 rows; every row it writes comes here too, so the user can look back
// through minutes in full time detail and hours in coarser detail. Level 0 has a row for every live row, level n one for 4^n of them with
// the HIGHEST level of each column, so a short burst is never lost. Each level has its share of the memory and drops its own oldest rows;
// the coarser levels reach further back. When the memory is too small for a level's time, neighbouring columns are merged (the highest
// again), down to kMinCols. A row knows its time and its band, so after a retune the old ones are drawn at their true frequencies.
// RAM only, one thread. Pure (no ImGui, no App): tested in tests/app/test_wf_history.cpp.
#pragma once
#include "spec_look.h"
#include "spec_pipe.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

namespace wfhist {

constexpr int kLevels = 6;       // rows of 1, 4, 16, 64, 256 and 1024 live rows
constexpr int kMinCols = 4096;   // columns are merged to make a level last longer, but not below this
constexpr int kNominalColumns = 4;   // the noise has the colour of the highest of this many live columns (as plt::WfView)
constexpr long long rowsOf(int level) { return 1LL << (2 * level); }

struct Row {
    long long seq = 0;       // the number of its first live row (Waterfall::rows counts them)
    int count = 0;           // live rows in it
    double t0 = 0, t1 = 0;   // when its first and its last live row came (seconds, the wall clock)
    double lo = 0, hi = 0;   // the band of its columns (MHz)
    float noise = 0;         // the median level of kNominalColumns columns of one live row: the colour the noise is drawn with
    bool first = false;      // the coarser level begins a row here too
    long long end() const { return seq + count; }
};

// The highest of each `per` (a power of two) columns: in itself for one, else a place in scratch (which needs `cols` bytes)
inline const uint8_t* mergeCols(const uint8_t* in, int cols, int per, uint8_t* scratch) {
    for (; per > 1; per /= 2) {
        cols /= 2;
        for (int i = 0; i < cols; i++) scratch[i] = std::max(in[2 * i], in[2 * i + 1]);
        in = scratch; scratch += cols;
    }
    return in;
}
inline void mergeRow(uint8_t* into, const uint8_t* row, int n) { for (int i = 0; i < n; i++) into[i] = std::max(into[i], row[i]); }

class History {
public:
    // The most memory it may take, everything included (MB); 0: off, and what was kept is given back. It fills as rows come.
    void setBudget(int mb) {
        const size_t bytes = (size_t)std::max(0, mb) << 20;
        if (bytes == budget_) return;
        if (!bytes) { clear(); budget_ = 0; return; }
        if (srcCols_) flush();
        budget_ = bytes;
        if (srcCols_) size(srcCols_, srcDt_);
    }
    bool on() const { return budget_ > 0; }
    void clear() { for (Level& l : lev_) l = Level(); std::vector<uint8_t>().swap(scratch_); std::vector<uint8_t>().swap(base_); srcCols_ = 0; end_ = 0; gen_++; }
    int gen() const { return gen_; }                // counts the clears: a picture made before one is no longer true
    size_t bytes() const {
        size_t n = scratch_.capacity() + base_.capacity();
        for (const Level& l : lev_) n += l.bytes + l.acc.capacity();
        return n;
    }
    long long end() const { return end_; }          // one past the newest row
    long long oldest() const {                      // the oldest live row that can still be shown
        long long o = end_;
        for (const Level& l : lev_) o = std::min(o, l.from());
        return o;
    }
    long long from(int level) const { return lev_[(size_t)level].from(); }
    int cols(int level) const { return lev_[(size_t)level].cols; }
    double seconds(int level) const {               // how far back the level reaches when it is full
        const Level& l = lev_[(size_t)level];
        return l.cols ? (double)(l.share / ((size_t)l.cols + sizeof(Row))) * (double)rowsOf(level) * srcDt_ : 0;
    }

    // Live row number seq (Waterfall::rows - 1 after it was written): cols levels over [lo, hi) MHz, taken at t (seconds, the wall clock).
    // rowDt: the seconds between rows (Waterfall::rowDt; it sizes the columns of the levels).
    void add(const uint8_t* lv, int cols, double lo, double hi, long long seq, double t, double rowDt) {
        if (!on() || !lv || cols < 1 || !(hi > lo)) return;
        if (seq < end_) clear();   // the count started again
        rowDt = std::max(rowDt, 1e-4);
        if (cols != srcCols_ || rowDt > 1.5 * srcDt_ || rowDt * 1.5 < srcDt_) { flush(); size(cols, rowDt); }
        // rows of two bands never share a coarser row, nor do the rows before and after a pause
        else if (lo != lo_ || hi != hi_ || seq != end_ || t < t_ || t - t_ > 1 + 4 * srcDt_) flush();
        lo_ = lo; hi_ = hi; t_ = t;
        Row r; r.seq = seq; r.count = 1; r.t0 = r.t1 = t; r.lo = lo; r.hi = hi; r.noise = (float)nominalNoise(lv, cols);
        const int c0 = lev_[0].cols;
        if (c0 != cols) { std::memcpy(base_.data(), mergeCols(lv, cols, cols / c0, scratch_.data()), (size_t)c0); lv = base_.data(); }
        store(0, r, lv);
        end_ = seq + 1;
    }

    // When live row s (a part of one is fine) came; NAN when it is not kept.
    double timeAt(double s) const {
        const long long q = (long long)std::floor(s);
        for (const Level& l : lev_) {
            const Ref r = l.find(q);
            if (!r.row || q >= r.row->end()) continue;
            const Row& w = *r.row;
            return w.count > 1 ? w.t0 + std::clamp((s - (double)w.seq) / (w.count - 1), 0.0, 1.0) * (w.t1 - w.t0) : w.t0;
        }
        return NAN;
    }
    // The live row that was the newest at time t: the oldest kept for a time before all of them
    long long rowAt(double t) const {
        for (const Level& l : lev_) {
            if (l.chunks.empty() || l.chunks.front().rows.front().t0 > t) continue;
            const auto c = std::upper_bound(l.chunks.begin(), l.chunks.end(), t, [](double v, const Chunk& k) { return v < k.rows.front().t0; }) - 1;
            const Row& w = *(std::upper_bound(c->rows.begin(), c->rows.end(), t, [](double v, const Row& r) { return v < r.t0; }) - 1);
            return w.t1 > w.t0 ? w.seq + (long long)(std::clamp((t - w.t0) / (w.t1 - w.t0), 0.0, 1.0) * (w.count - 1) + 1e-6) : w.end() - 1;
        }
        return oldest();
    }
    // The level (0..255) of live row s at a frequency; -1 where nothing is kept.
    int levelAt(long long s, double mhz) const {
        for (const Level& l : lev_) {
            const Ref r = l.find(s);
            if (!r.row || s >= r.row->end()) continue;
            const double c = std::floor((mhz - r.row->lo) / (r.row->hi - r.row->lo) * r.cols);
            return c >= 0 && c < r.cols ? r.lv[(size_t)c] : -1;
        }
        return -1;
    }

    // The level whose rows a picture with q live rows (a power of two) in a line is made from
    static int levelFor(long long q) { int l = 0; while (l + 1 < kLevels && rowsOf(l + 1) <= q) l++; return l; }

    // The parts of [a, b) and the level each is taken from, so that every live row is there exactly once: the wanted level, finer ones for
    // the newest rows (a coarse row still filling), coarser ones for what the wanted level has dropped.
    struct Part { long long a, b; int level; };
    std::vector<Part> parts(long long a, long long b, int want) const {
        std::vector<Part> out;
        auto put = [&](long long x, long long y, int l) { x = std::max(x, a); y = std::min(y, b); if (x < y) out.push_back({x, y, l}); };
        long long low = lev_[(size_t)want].from(), top = lev_[(size_t)want].end();   // what is covered so far
        put(low, top, want);
        for (int l = want - 1; l >= 0; l--) {
            const long long f = std::max(top, from(l)), e = lev_[(size_t)l].end();
            if (e <= f) continue;
            put(f, e, l); top = e; low = std::min(low, f);
        }
        auto older = [&](int l) { if (const long long f = from(l); f < low) { put(f, low, l); low = f; } };
        for (int l = want + 1; l < kLevels; l++) older(l);
        for (int l = want - 1; l >= 0; l--) older(l);
        return out;
    }
    // Where the live rows (the oldest of them: number `live`) hand over to the store in a picture with q rows in a line: a line boundary,
    // and the start of a coarser row if only those are left there, so nothing shows on both sides.
    long long join(long long live, long long q) const {
        auto up = [](long long v, long long m) { return (v + m - 1) / m * m; };
        long long j = up(std::max(0LL, live), q);
        for (int l = levelFor(q); l + 1 < kLevels && lev_[(size_t)l].from() > j; l++) j = up(j, std::max(q, rowsOf(l + 1)));
        return j;
    }

    // fn(row, levels, columns) for the rows of a level that touch [a, b), oldest first
    template <class Fn> void eachRow(int level, long long a, long long b, Fn fn) const {
        const Level& l = lev_[(size_t)level];
        for (size_t c = l.chunkOf(a); c < l.chunks.size(); c++) {
            const Chunk& k = l.chunks[c];
            for (size_t i = 0; i < k.rows.size(); i++) {
                if (k.rows[i].seq >= b) return;
                if (k.rows[i].end() > a) fn(k.rows[i], k.lv.data() + i * (size_t)k.cols, k.cols);
            }
        }
    }

private:
    struct Chunk { int cols = 0, cap = 0; std::vector<uint8_t> lv; std::vector<Row> rows; };   // memory comes in these (a 32nd of a level at most)
    static size_t chunkBytes(int cols, int cap) { return (size_t)cap * ((size_t)cols + sizeof(Row)) + sizeof(Chunk); }
    struct Ref { const Row* row = nullptr; const uint8_t* lv = nullptr; int cols = 0; };
    struct Level {
        std::deque<Chunk> chunks;
        size_t bytes = 0, share = 0;
        int cols = 0;
        bool dropped = false;         // it has lost its oldest rows
        std::vector<uint8_t> acc;     // the row being made (levels 1 and up)
        Row cur;
        long long from_ = std::numeric_limits<long long>::max();
        long long end() const { return chunks.empty() ? 0 : chunks.back().rows.back().end(); }
        // the oldest row that starts together with one of the coarser level: all before it is taken from there
        long long from() const { return from_; }
        void findFrom() {
            from_ = chunks.empty() ? std::numeric_limits<long long>::max() : end();
            for (const Chunk& c : chunks) for (const Row& r : c.rows) if (r.first || !dropped) { from_ = r.seq; return; }
        }
        size_t chunkOf(long long s) const {   // the last chunk that starts at or before s (0: none does)
            const auto it = std::upper_bound(chunks.begin(), chunks.end(), s, [](long long v, const Chunk& c) { return v < c.rows.front().seq; });
            return it == chunks.begin() ? 0 : (size_t)(it - chunks.begin()) - 1;
        }
        Ref find(long long s) const {
            if (chunks.empty() || s < chunks.front().rows.front().seq) return {};
            const Chunk& c = chunks[chunkOf(s)];
            const auto it = std::upper_bound(c.rows.begin(), c.rows.end(), s, [](long long v, const Row& r) { return v < r.seq; }) - 1;
            return {&*it, c.lv.data() + (size_t)(it - c.rows.begin()) * (size_t)c.cols, c.cols};
        }
    };
    std::array<Level, kLevels> lev_;
    size_t budget_ = 0;
    int srcCols_ = 0;
    double srcDt_ = 0, lo_ = 0, hi_ = 0, t_ = 0;
    long long end_ = 0;
    int gen_ = 0;
    std::vector<uint8_t> scratch_, base_;   // srcCols_ each: the halves on the way to fewer columns; the row at the columns of level 0

    size_t shareOf(int level, int cols) const {   // of what is left beside the working rows
        static constexpr double part[kLevels] = {0.50, 0.20, 0.12, 0.08, 0.05, 0.05};
        const size_t work = (size_t)cols * (kLevels + 1) + (64 << 10);   // a row being made for each level but the first, scratch_ and base_; the lists of chunks
        return budget_ > work ? (size_t)((double)(budget_ - work) * part[level]) : 0;
    }
    // The columns of each level: as many as come, halved until the level reaches back far enough in its share of the memory
    void size(int cols, double rowDt) {
        static constexpr double seconds[kLevels] = {120, 420, 1800, 5400, 4 * 3600, 12 * 3600};
        srcCols_ = cols; srcDt_ = rowDt;
        int c = cols;
        for (int l = 0; l < kLevels; l++) {
            Level& v = lev_[(size_t)l];
            v.share = shareOf(l, cols);
            while (c / 2 >= kMinCols && c % 2 == 0 && (double)v.share / (c + sizeof(Row)) * rowDt * (double)rowsOf(l) < seconds[l]) c /= 2;
            v.cols = c;
            trim(v, 0);
        }
        auto fresh = [](std::vector<uint8_t>& v, int n) { std::vector<uint8_t>().swap(v); v.resize((size_t)n); };   // the old memory goes first
        for (size_t l = 1; l < kLevels; l++) fresh(lev_[l].acc, lev_[l].cols);
        fresh(scratch_, cols); fresh(base_, cols);
    }
    static void trim(Level& l, size_t room) {
        while (!l.chunks.empty() && l.bytes + room > l.share) {
            l.bytes -= chunkBytes(l.chunks.front().cols, l.chunks.front().cap);
            l.chunks.pop_front(); l.dropped = true;
        }
        l.findFrom();
    }
    void store(int level, Row& r, const uint8_t* lv) {
        Level& l = lev_[(size_t)level];
        const bool more = level + 1 < kLevels;
        r.first = !more || lev_[(size_t)level + 1].cur.count == 0;
        if (l.chunks.empty() || l.chunks.back().cols != l.cols || (int)l.chunks.back().rows.size() == l.chunks.back().cap) {
            const size_t one = (size_t)l.cols + sizeof(Row);
            const int cap = (int)std::max<size_t>(1, std::min<size_t>(l.share / 32, size_t(1) << 20) / one);
            Chunk c;
            if (l.bytes + chunkBytes(l.cols, cap) > l.share && !l.chunks.empty()) {   // full: the oldest chunk's memory is used again
                if (l.chunks.front().cols == l.cols && l.chunks.front().cap == cap) {
                    c = std::move(l.chunks.front()); c.rows.clear();
                    l.chunks.pop_front(); l.bytes -= chunkBytes(l.cols, cap); l.dropped = true;
                }
                trim(l, chunkBytes(l.cols, cap));
            }
            if (chunkBytes(l.cols, cap) > l.share) return;   // not even one row fits
            c.cols = l.cols; c.cap = cap; c.lv.resize((size_t)cap * (size_t)l.cols); c.rows.reserve((size_t)cap);
            l.bytes += chunkBytes(l.cols, cap);
            l.chunks.push_back(std::move(c));
        }
        Chunk& c = l.chunks.back();
        std::memcpy(c.lv.data() + c.rows.size() * (size_t)c.cols, lv, (size_t)c.cols);
        c.rows.push_back(r);
        l.findFrom();
        if (!more) return;
        Level& n = lev_[(size_t)level + 1];
        // the row into the coarser one being made
        const uint8_t* m = mergeCols(lv, l.cols, l.cols / n.cols, scratch_.data());
        if (n.cur.count == 0) { n.cur = r; std::memcpy(n.acc.data(), m, (size_t)n.cols); }
        else {
            mergeRow(n.acc.data(), m, n.cols);
            n.cur.noise += (r.noise - n.cur.noise) * (float)r.count / (float)(n.cur.count + r.count);
            n.cur.count += r.count; n.cur.t1 = r.t1;
        }
        if (n.cur.end() % rowsOf(level + 1) == 0) close(level + 1);
    }
    void close(int level) {
        Level& l = lev_[(size_t)level];
        if (l.cur.count == 0) return;
        Row r = l.cur;
        l.cur = Row();
        store(level, r, l.acc.data());
    }
    void flush() { for (int l = 1; l < kLevels; l++) close(l); }

    static int nominalNoise(const uint8_t* lv, int cols) {
        int hist[256] = {}, n = 0;
        const int step = std::max(kNominalColumns, cols / 1024 / kNominalColumns * kNominalColumns);   // about a thousand places of the row
        for (int c = 0; c + 4 <= cols; c += step, n++) hist[std::max(std::max(lv[c], lv[c + 1]), std::max(lv[c + 2], lv[c + 3]))]++;
        for (int v = 0, sum = 0; v < 256; v++) if ((sum += hist[v]) * 2 >= n) return v;
        return 0;
    }
};

// The store as a picture: a line for each q live rows (a power of two, lines start at multiples of it) and a column for each pixel, newest
// line first. As in the live view (wf_view.h) a pixel is the highest of what it covers and the noise keeps its colour.
struct View {
    bool steadyNoise = true, lowPass = false;   // as WfView::steadyNoise and its LowPass mode
    long long top = 0;             // the line number (its live rows: line * q ... + q - 1) of px row 0; row i is line top - i
    long long q = 0;
    int rows = 0, cols = 0;
    std::vector<uint32_t> px;      // rows x cols; black where nothing is kept
    int madeLines = 0;             // lines worked out by the last build (the others were kept from before)

    // The lines that touch the live rows [a, b) over [visLo, visHi) MHz; gen: changes with the colour table (Waterfall::lutGen). False when
    // nothing changed.
    bool build(const History& h, long long a, long long b, long long nq, double visLo, double visHi, int ncols, const uint32_t* lut, int gen) {
        const long long g0 = std::max(0LL, a) / nq, g1 = std::max(g0, (b - 1) / nq);
        const int n = (int)(g1 - g0 + 1);
        const bool scale = nq == q && ncols == cols && std::abs((visHi - visLo) - (hi_ - lo_)) <= 1e-9 * (visHi - visLo);
        const bool same = scale && visLo == lo_ && visHi == hi_ && gen == gen_ && h.gen() == histGen_ && steadyNoise == steady_ && lowPass == low_;
        madeLines = 0;
        if (same && top == g1 && rows == n && (h.end() == end_ || (g1 + 1) * nq + edge() <= end_)) return false;
        if (!scale || h.gen() != histGen_) shifts_.clear();
        std::vector<uint32_t> old;
        const long long oldTop = top, oldLow = top - rows + 1;
        if (same) old.swap(px);
        q = nq; top = g1; rows = n; cols = ncols; lo_ = visLo; hi_ = visHi; gen_ = gen; histGen_ = h.gen(); steady_ = steadyNoise; low_ = lowPass;
        px.resize((size_t)n * (size_t)cols);
        // lines of the picture before that were complete are only moved
        const long long k0 = std::max(g0, oldLow), k1 = std::min({g1, oldTop, end_ / q - 1 - edge()});
        end_ = h.end();
        if (old.empty() || k1 < k0) { make(h, g0, g1, lut); return true; }
        for (long long g = k0; g <= k1; g++) std::memcpy(line(g), old.data() + (size_t)(oldTop - g) * (size_t)cols, (size_t)cols * 4);
        if (g0 < k0) make(h, g0, k0 - 1, lut);
        if (k1 < g1) make(h, k1 + 1, g1, lut);
        return true;
    }
    uint32_t* line(long long g) { return px.data() + (size_t)(top - g) * (size_t)cols; }

private:
    // How far the noise of a line lies from its usual colour (more columns and rows behind a pixel: brighter), for the rows of one level
    // and one column width; kept until the zoom changes
    struct Shift { int level = 0; double width = 0; int by = 0, build = 0; bool known = false; };
    double lo_ = 0, hi_ = 0;
    int gen_ = -1, histGen_ = -1, builds_ = 0;
    bool steady_ = false, low_ = false;
    long long end_ = 0;
    std::vector<Shift> shifts_;
    std::vector<uint8_t> lev_, pix_, sum_, seen_;

    int edge() const { return lowPass ? 1 : 0; }   // the neighbour lines a line is made from

    void make(const History& h, long long g0, long long g1, const uint32_t* lut) {
        madeLines += (int)(g1 - g0 + 1);
        builds_++;
        const long long e0 = std::max(0LL, g0 - edge()), e1 = g1 + edge();
        const size_t C = (size_t)cols, n = (size_t)(e1 - e0 + 1);
        lev_.assign(n * C, 0); seen_.assign(n, 0); pix_.resize(C);
        for (const History::Part& p : h.parts(e0 * q, (e1 + 1) * q, History::levelFor(q))) {
            Row at; const uint8_t* from = nullptr; int fromCols = 0; long long g = 0, last = 0;   // the lines [g, last] that `from` goes to
            auto put = [&] {
                if (!from) return;
                spipe::pixelLevels(from, fromCols, at.lo, at.hi, lo_, hi_, cols, pix_.data(), 0);
                if (const int by = steadyNoise ? shiftOf(h, p, at, fromCols) : 0) for (uint8_t& v : pix_) v = v == 0 ? 0 : (uint8_t)std::clamp(v + by, 1, 255);   // 0 stays: no signal, or no data
                for (; g <= last; g++) { mergeRow(lev_.data() + (size_t)(g - e0) * C, pix_.data(), cols); seen_[(size_t)(g - e0)] = 1; }
            };
            h.eachRow(p.level, p.a, p.b, [&](const Row& r, const uint8_t* lv, int c) {
                const long long a = std::max(r.seq, p.a) / q, b = (std::min(r.end(), p.b) - 1) / q;
                if (from && a == last && b == last && g == last && c == fromCols && r.lo == at.lo && r.hi == at.hi) {   // the rows of a line together: they need the pixels once
                    if (from != sum_.data()) { sum_.assign(from, from + c); from = sum_.data(); }
                    mergeRow(sum_.data(), lv, c);
                    return;
                }
                put();
                at = r; from = lv; fromCols = c; g = a; last = b;
            });
            put();
        }
        for (long long g = g0; g <= g1; g++) {
            uint32_t* o = line(g);
            const size_t i = (size_t)(g - e0);
            if (!seen_[i]) { std::fill(o, o + cols, 0xFF000000u); continue; }
            const uint8_t* s = lev_.data() + i * C;
            if (lowPass) {
                slook::lowpassRow(i + 1 < n && seen_[i + 1] ? s + C : nullptr, s, i > 0 && seen_[i - 1] ? s - C : nullptr, cols, pix_.data());
                s = pix_.data();
            }
            for (int x = 0; x < cols; x++) o[x] = lut[s[x]];
        }
    }
    int shiftOf(const History& h, const History::Part& p, const Row& r, int c) {
        const double width = (r.hi - r.lo) / c;
        auto it = std::find_if(shifts_.begin(), shifts_.end(), [&](const Shift& s) { return s.level == p.level && std::abs(s.width - width) < 1e-9 * width; });
        if (it == shifts_.end()) { shifts_.push_back({p.level, width}); it = shifts_.end() - 1; }
        if (!it->known && it->build != builds_) { it->build = builds_; measure(h, p, r, c, *it); }
        return it->by;
    }
    void measure(const History& h, const History::Part& p, const Row& first, int c, Shift& s) {   // over up to eight lines and the whole band
        const long long per = std::max(1LL, q / rowsOf(p.level));
        const int w = std::clamp((int)std::lround((first.hi - first.lo) / ((hi_ - lo_) / cols)), 1, c);
        std::vector<uint8_t> one((size_t)w), sum((size_t)w);
        int lines = 0, inLine = 0;
        double off = 0, noise = 0;
        h.eachRow(p.level, first.seq, std::min(p.b, first.seq + 8 * std::max(q, rowsOf(p.level))), [&](const Row& r, const uint8_t* lv, int rc) {
            if (rc != c || std::abs((r.hi - r.lo) - (first.hi - first.lo)) > 1e-9 * (r.hi - r.lo)) return;
            spipe::pixelLevels(lv, c, r.lo, r.hi, r.lo, r.hi, w, one.data(), 0);
            if (inLine == 0) { sum = one; noise = 0; } else mergeRow(sum.data(), one.data(), w);
            noise += r.noise;
            if (++inLine < per) return;
            std::nth_element(sum.begin(), sum.begin() + w / 2, sum.end());
            off += noise / inLine - sum[(size_t)w / 2]; lines++; inLine = 0;
        });
        if (lines) s.by = (int)std::lround(off / lines);
        s.known = lines >= 4;   // few rows yet: measured again
    }
};

// The labels of a time scale over the live rows [a, b): (row, wall clock time) at whole steps of time, at most about `want` of them, oldest
// first. None in a gap (paused, or the radio stopped).
inline std::vector<std::pair<double, double>> timeTicks(const History& h, double a, double b, int want) {
    std::vector<std::pair<double, double>> out;
    a = std::max(a, (double)h.oldest()); b = std::min(b, (double)h.end() - 1);
    const double t0 = h.timeAt(a), t1 = h.timeAt(b);
    if (!(b > a) || !(t1 > t0) || want < 1) return out;
    static constexpr double steps[] = {1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600, 7200, 10800, 21600, 43200, 86400};
    double step = steps[std::size(steps) - 1];
    for (const double s : steps) if ((t1 - t0) / s <= want) { step = s; break; }
    if ((t1 - t0) / step > 10.0 * want) return out;   // the clock was set by days
    for (double t = std::ceil(t0 / step) * step; t <= t1; t += step) {
        const double r = (double)h.rowAt(t);
        if (r < a || r > b || t - h.timeAt(r) > step / 2 || (!out.empty() && r <= out.back().first)) continue;
        out.push_back({r, t});
    }
    return out;
}

}  // namespace wfhist
