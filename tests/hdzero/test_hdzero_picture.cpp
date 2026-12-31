// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero picture blocks: the decoder against a plain reference written from the layout bit by bit (random cells, so every table entry is
// used), round trip through the test encoder, pieces and lost stretches, doubtful amplitude bits, ranges on threads, and random input.
#include "dect2/hdzero/hdzero_picture.h"
#include "dect2/hdzero/hdzero_picture_gen.h"
#include "dect2/tv/player.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;
using namespace dect2::hdzero;

static std::mt19937 rng(12345);

// ---- the reference: one block, slow and literal ----
namespace ref {
struct Reader {
    std::vector<int> bit;
    size_t pos = 0;
    unsigned get(int n) {
        unsigned v = 0;
        for (int i = 0; i < n; i++, pos++) v = v * 2 + (unsigned)(pos < bit.size() ? bit[pos] : 0);
        return v;
    }
};
static const char* kCodes =
    "00 11 22 33 44 55 66 10 20 21 30 31 32 40 41 42 43 50 51 52 53 54 60 61 62 63 64 65 13 24 35 46 "
    "70 71 72 73 74 75 76 77 80 81 82 83 84 85 86 87 88 02 03 04 14 15 16 25 26 36 37 47 48 57 58 68";
static const char* kPairs = "00 11 22 33 03 30 13 31 04 40 14 41 24 42 20 44";
static const char* kOrder = "00 01 10 20 11 02 03 12 21 30 40 31 22 13 04 05 14 23 32 41 50 60 51 42 33 24 15 06 07 16 25 34";
static int digit(const char* s, unsigned entry, int which) { return s[entry * 3 + (unsigned)which] - '0'; }

static void block(const uint8_t* cell, int cells, bool luma, uint8_t* out, int stride) {
    Reader r;
    for (int i = 0; i < cells; i++) { r.bit.push_back(cell[i] & 1); r.bit.push_back((cell[i] >> 1) & 1); }
    for (int i = 0; i < cells; i++) { r.bit.push_back((cell[i] >> 2) & 1); r.bit.push_back((cell[i] >> 3) & 1); }
    double f[8][8] = {};
    auto set = [&](int k, double v) { f[digit(kOrder, (unsigned)k, 0)][digit(kOrder, (unsigned)k, 1)] = v; };
    auto coef = [](unsigned neg, unsigned m, int step, int p, int q) { return m ? (neg ? -1.0 : 1.0) * m * step : neg ? -(double)q : (double)p; };
    auto head = [&](unsigned code, int meanStep, int step, int p, int q) {
        const int L = digit(kCodes, code, 0), w = digit(kCodes, code, 1);
        unsigned neg[4];
        for (unsigned& n : neg) n = r.get(1);
        const unsigned m = r.get(L);
        set(0, (neg[0] ? -1.0 : 1.0) * m * meanStep);
        for (int k = 1; k < 4; k++) { const unsigned v = r.get(w); set(k, coef(neg[k], v, step, p, q)); }
    };
    auto group = [&](int first, int count, int wa, int wb, int step, int p, int q) {
        if (!wa && !wb) return;
        unsigned neg[8];
        for (int i = 0; i < count; i++) neg[i] = r.get(1);
        for (int i = 0; i < count; i++) { const unsigned m = r.get(i < count / 2 ? wa : wb); set(first + i, coef(neg[i], m, step, p, q)); }
    };
    if (luma) {
        const unsigned code = r.get(6);
        const int w4 = (int)r.get(3);
        const unsigned two = r.get(4);
        const int w12 = (int)r.get(3), w16 = (int)r.get(3), w24 = (int)r.get(2);
        head(code, 1024, 1024, 384, 512);
        group(4, 4, w4, w4, 2048, 768, 1024);
        group(8, 4, digit(kPairs, two, 0), digit(kPairs, two, 1), r.pos > 64 ? 4096 : 2048, 768, 1024);
        group(12, 4, w12, w12, r.pos > 64 ? 4096 : 2048, 768, 1024);
        group(16, 8, w16, w16, r.pos > 64 ? 3072 : r.pos > 48 ? 1536 : 768, 0, 0);
        group(24, 8, w24, w24, 768, 0, 0);
    } else {
        const unsigned code = r.get(5);
        const int w4 = (int)r.get(3), w8 = (int)r.get(2);
        if (code) head(code, 256, 160, 60, 80);
        group(4, 4, w4, w4, 80, 20, 40);
        group(8, 8, w8, w8, 40, 0, 0);
    }
    const double pi = std::acos(-1.0), scale = luma ? 128.0 / 24576 : 127.0 / 1920;
    for (int y = 0; y < 8; y++)
        for (int x = 0; x < 8; x++) {
            double s = 0;
            for (int u = 0; u < 8; u++)
                for (int v = 0; v < 8; v++)
                    s += f[u][v] * scale * std::sqrt((u ? 2.0 : 1.0) / 8) * std::cos(pi * (y + 0.5) * u / 8) * std::sqrt((v ? 2.0 : 1.0) / 8) * std::cos(pi * (x + 0.5) * v / 8);
            out[y * stride + x] = (uint8_t)std::clamp(std::floor(128.5 + s), 0.0, 255.0);
        }
}

static PicturePlanes picture(const PictureShape& s, const std::vector<uint8_t>& cells) {
    PicturePlanes p;
    p.black(s.width(), s.height());
    const int cl = s.lumaCells(), cc = s.chromaCells();
    for (size_t u = 0; u < s.units(); u++) {
        const int ux = (int)(u % (size_t)s.unitsAcross), uy = (int)(u / (size_t)s.unitsAcross);
        const uint8_t* c = &cells[u * (size_t)s.cellsPerUnit];
        uint8_t* y = &p.y[(size_t)(uy * 8 * s.width() + ux * 16)];
        const size_t at = (size_t)(uy * 8 * s.width() / 2 + ux * 8);
        block(c, cl, true, y, s.width());
        block(c + cl, cl, true, y + 8, s.width());
        block(c + 2 * cl, cc, false, &p.cb[at], s.width() / 2);
        block(c + 2 * cl + cc, cc, false, &p.cr[at], s.width() / 2);
    }
    return p;
}
} // namespace ref

static const int kSizes[4] = {54, 56, 62, 66};

static std::vector<uint8_t> randomCells(size_t n) {
    std::vector<uint8_t> v(n);
    for (auto& c : v) c = (uint8_t)(rng() & 15);
    return v;
}

static const PicturePlanes& decode(PictureDecoder& d, const std::vector<uint8_t>& cells, const uint8_t* rel = nullptr) {
    d.feed(0, cells.size(), cells.data(), rel);
    return d.finish();
}

static bool same(const PicturePlanes& a, const PicturePlanes& b) { return a.y == b.y && a.cb == b.cb && a.cr == b.cr; }

static double psnr(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    double e = 0;
    for (size_t i = 0; i < a.size(); i++) e += (a[i] - b[i]) * (double)(a[i] - b[i]);
    return e == 0 ? 99 : 10 * std::log10(255.0 * 255.0 * (double)a.size() / e);
}

static void againstReference() {
    for (int cpu : kSizes) {
        const PictureShape s{12, 40, cpu};
        PictureDecoder d;
        CHECK(d.configure(s), "configure %d", cpu);
        long off = 0, worst = 0, total = 0;
        for (int round = 0; round < 3; round++) {
            std::vector<uint8_t> cells = randomCells(s.cells());
            if (round == 2)   // mostly quiet blocks: the flat and near flat paths
                for (auto& c : cells) if (rng() % 8) c = 0;
            const PicturePlanes a = decode(d, cells), b = ref::picture(s, cells);
            auto cmp = [&](const std::vector<uint8_t>& x, const std::vector<uint8_t>& y) {
                for (size_t i = 0; i < x.size(); i++, total++) {
                    const long diff = std::abs(x[i] - y[i]);
                    off += diff != 0;
                    worst = std::max(worst, diff);
                }
            };
            cmp(a.y, b.y); cmp(a.cb, b.cb); cmp(a.cr, b.cr);
        }
        CHECK(worst <= 1 && off * 500 < total, "unit %d against the reference: worst %ld, %ld of %ld pixels differ", cpu, worst, off, total);
    }
}

static void roundTrip() {
    for (int cpu : kSizes) {
        const PictureShape s{20, 30, cpu};
        const PicturePlanes src = testPicture(s.width(), s.height(), 3);
        const std::vector<uint8_t> cells = encodePicture(s, src);
        CHECK(cells.size() == s.cells(), "encoder gave %zu cells", cells.size());
        PictureDecoder d;
        d.configure(s);
        const PicturePlanes& out = decode(d, cells);
        const double y = psnr(src.y, out.y), cb = psnr(src.cb, out.cb), cr = psnr(src.cr, out.cr);
        printf("  unit %d: PSNR Y %.1f, Cb %.1f, Cr %.1f dB\n", cpu, y, cb, cr);
        CHECK(y > 28 && cb > 32 && cr > 32, "unit %d round trip: %.1f %.1f %.1f dB", cpu, y, cb, cr);
        CHECK(d.stats().units == s.units() && d.stats().unitsKept == 0 && d.stats().blocksDoubtful == 0, "statistics of a clean picture");
        VideoFrame f;
        toVideoFrame(out, 16.0 / 9, f);
        CHECK(f.w == s.width() && f.h == s.height() && f.y == out.y && f.uv.size() == (size_t)f.w * (size_t)f.h / 2 && !f.bt709 && f.fullRange, "video frame");
        const size_t cw = (size_t)f.w / 2, r = 7;
        CHECK(f.uv[r * (size_t)f.w + 10] == (out.cb[2 * r * cw + 5] + out.cb[(2 * r + 1) * cw + 5] + 1) / 2 &&
              f.uv[r * (size_t)f.w + 11] == (out.cr[2 * r * cw + 5] + out.cr[(2 * r + 1) * cw + 5] + 1) / 2, "video frame colour");
    }
}

static void piecesAndLoss() {
    const PictureShape s{20, 30, 62};
    const std::vector<uint8_t> first = randomCells(s.cells()), second = randomCells(s.cells());
    PictureDecoder whole;
    whole.configure(s);
    const PicturePlanes a = decode(whole, first), b = decode(whole, second);
    for (size_t piece : {(size_t)1, (size_t)823}) {
        PictureDecoder d;
        d.configure(s);
        for (size_t i = 0; i < first.size(); i += piece) d.feed(i, std::min(piece, first.size() - i), &first[i], nullptr);
        CHECK(same(d.finish(), a), "pieces of %zu", piece);
    }
    // three lost symbols: cells 2000..4468 never arrive; in the middle of them some arrive with no reliability
    PictureDecoder d;
    d.configure(s);
    decode(d, first);
    const size_t from = 2000, to = 2000 + 3 * 823;
    std::vector<uint8_t> rel(s.cells(), 200);
    d.feed(0, from, second.data(), rel.data());
    d.feed(3000, 100, &second[3000], std::vector<uint8_t>(100, 0).data());
    d.feed(to, s.cells() - to, &second[to], rel.data());
    const PicturePlanes& c = d.finish();
    const int cl = s.lumaCells(), cc = s.chromaCells();
    uint32_t kept = 0, blocks = 0;
    int wrong = 0;
    for (size_t u = 0; u < s.units(); u++) {
        const size_t ux = u % 20, uy = u / 20, base = u * 62;
        const int off[5] = {0, cl, 2 * cl, 2 * cl + cc, 2 * cl + 2 * cc};
        bool any = false;
        for (int k = 0; k < 4; k++) {
            const bool lost = base + (size_t)off[k] < to && base + (size_t)off[k + 1] > from;
            any |= lost;
            blocks += lost;
            const PicturePlanes& want = lost ? a : b;
            const size_t stride = k < 2 ? 320 : 160, x0 = k < 2 ? ux * 16 + (size_t)k * 8 : ux * 8;
            const auto& got = k < 2 ? c.y : k == 2 ? c.cb : c.cr;
            const auto& ref = k < 2 ? want.y : k == 2 ? want.cb : want.cr;
            for (size_t y = uy * 8; y < uy * 8 + 8; y++) wrong += !std::equal(&got[y * stride + x0], &got[y * stride + x0] + 8, &ref[y * stride + x0]);
        }
        kept += any;
    }
    CHECK(wrong == 0, "lost stretch: %d block rows are neither the old nor the new picture as they should be", wrong);
    CHECK(d.stats().unitsKept == kept && d.stats().blocksKept == blocks && kept > 30, "lost stretch counts: %u units %u blocks, wanted %u %u",
          d.stats().unitsKept, d.stats().blocksKept, kept, blocks);
    // the next picture starts with no cells: nothing fed, everything kept
    const PicturePlanes before = c;
    CHECK(same(d.finish(), before) && d.stats().unitsKept == s.units(), "an empty picture keeps the last one");
}

// Amplitude bits wrong in cells known to be weak: the rule must beat believing them.
static void doubtful() {
    for (int cpu : kSizes) {
        const PictureShape s{20, 30, cpu};
        const PicturePlanes src = testPicture(s.width(), s.height(), 3), old = testPicture(s.width(), s.height(), 9);
        std::vector<uint8_t> cells = encodePicture(s, src), rel(s.cells(), 200);
        const std::vector<uint8_t> oldCells = encodePicture(s, old);
        for (size_t i = 0; i < cells.size(); i++)
            if (rng() % 4 == 0) { rel[i] = 60; cells[i] ^= (uint8_t)((1 + rng() % 3) << 2); }
        PictureDecoder d, blind;
        d.configure(s);
        blind.configure(s);
        decode(d, oldCells);
        const double kept = psnr(src.y, d.picture().y);
        const double with = psnr(src.y, decode(d, cells, rel.data()).y), without = psnr(src.y, decode(blind, cells).y);
        printf("  unit %d, a quarter of the cells weak with wrong amplitude: Y %.1f dB with the rule, %.1f believing them, %.1f old picture\n", cpu, with, without, kept);
        CHECK(with > without + 0.8, "doubtful rule %d: %.1f, %.1f, %.1f", cpu, with, without, kept);
        CHECK(d.stats().blocksDoubtful > s.units() && d.stats().blocksKept == 0, "doubtful counts");
    }
    // A doubtful mean: the picture before, held to what the trusted bits say. Unit 54, the Cb block (cells 38..45): code 6 (6 bit mean),
    // mean 40 = 101000 in bits 14..19, of which 14 and 15 are sign bits and 16..19 amplitude bits.
    const PictureShape s{1, 1, 54};
    std::vector<uint8_t> cells(54, 0), rel(54, 200);
    for (int bit : {2, 3, 14, 16}) cells[(size_t)(38 + (bit < 16 ? bit / 2 : (bit - 16) / 2))] |= (uint8_t)(1 << ((bit & 1) + (bit < 16 ? 0 : 2)));
    auto level = [](const PictureDecoder& d) { int sum = 0; for (uint8_t v : d.picture().cb) sum += v; return sum / 64; };
    PictureDecoder d;
    d.configure(s);
    decode(d, cells, rel.data());
    const int sure = level(d);
    std::fill(rel.begin(), rel.end(), 60);
    decode(d, cells, rel.data());
    CHECK(std::abs(sure - 213) <= 1 && level(d) == sure, "doubtful mean that agrees with the picture before: %d, sure %d", level(d), sure);
    d.reset();
    decode(d, cells, rel.data());
    CHECK(std::abs(level(d) - 196) <= 1, "doubtful mean after grey: the lowest the sign bits allow, got %d", level(d));
}

static void threads() {
    const PictureShape s{45, 67, 66};
    const std::vector<uint8_t> cells = randomCells(s.cells());
    PictureDecoder a, b;
    a.configure(s);
    b.configure(s);
    decode(a, cells);
    b.feed(0, cells.size(), cells.data(), nullptr);
    PictureStats part[4];
    std::vector<std::thread> t;
    for (size_t i = 0; i < 4; i++) t.emplace_back([&, i] { part[i] = b.decodeUnits(i * 754, i == 3 ? (size_t)-1 : 754); });
    for (auto& th : t) th.join();
    for (int i = 1; i < 4; i++) part[0] += part[i];
    b.endPicture(part[0]);
    CHECK(same(a.picture(), b.picture()) && b.stats().units == s.units(), "four ranges on four threads");
}

// a million units of anything, in pieces that are cut, shuffled and out of range
static void anything() {
    PictureDecoder d;
    CHECK(!d.configure({0, 8, 62}) && !d.configure({8, 8, 60}) && !d.configure({8, 1000, 62}), "bad shapes are refused");
    d.feed(0, 10, nullptr, nullptr);
    d.finish();
    size_t units = 0;
    std::vector<uint8_t> v(4096), r(4096);
    while (units < 1000000) {
        const PictureShape s{1 + (int)(rng() % 90), 1 + (int)(rng() % 135), kSizes[rng() % 4]};
        d.configure(s, {(uint8_t)(rng() % 64), (uint8_t)(rng() % 256)});
        const size_t total = s.cells(), pieces = total / 1500;
        for (size_t i = 0; i <= pieces; i++) {
            const size_t n = rng() % 4096, at = rng() % 8 ? std::min(total, i * 1500) : rng() % 32 ? rng() % (total + 100) : (size_t)-(int)(rng() % 100);
            for (size_t k = 0; k < n; k++) { v[k] = (uint8_t)rng(); r[k] = (uint8_t)(rng() % 16 ? 255 - rng() % 64 : rng()); }
            std::vector<uint8_t> vc(v.begin(), v.begin() + (long)n), rc(r.begin(), r.begin() + (long)n);   // exact size for the sanitiser
            d.feed(at, n, vc.data(), rng() % 4 ? rc.data() : nullptr);
        }
        d.decodeUnits(rng() % (s.units() + 3), rng() % 2 ? rng() % 50 : (size_t)-1);
        d.finish();
        units += s.units();
        CHECK(d.stats().units == s.units(), "units decoded");
    }
}

int main() {
    againstReference();
    roundTrip();
    piecesAndLoss();
    doubtful();
    threads();
    anything();
    return testSummary("hdzero_picture");
}
