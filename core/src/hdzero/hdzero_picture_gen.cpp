// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdzero/hdzero_picture_gen.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace hdzero {
namespace {

// Code table, each entry as the two digits L, w
constexpr int kLw[64] = {
     0, 11, 22, 33, 44, 55, 66, 10,   20, 21, 30, 31, 32, 40, 41, 42,
    43, 50, 51, 52, 53, 54, 60, 61,   62, 63, 64, 65, 13, 24, 35, 46,
    70, 71, 72, 73, 74, 75, 76, 77,   80, 81, 82, 83, 84, 85, 86, 87,
    88,  2,  3,  4, 14, 15, 16, 25,   26, 36, 37, 47, 48, 57, 58, 68};
constexpr int kTwo[16] = {0, 11, 22, 33, 3, 30, 13, 31, 4, 40, 14, 41, 24, 42, 20, 44};   // digits a, b

struct Fields { int f[6]; };   // luma: code, w4, pair, w12, w16, w24; colour: code, w4, w8, -, -, -

struct BlockBits {
    uint8_t bit[320];
    int n = 0;
    void put(unsigned v, int width) {
        for (int i = width - 1; i >= 0; i--) bit[n++] = (v >> i) & 1;
    }
};

struct Choice { unsigned neg, mag; double got; };

// the value nearest to t that a sign and a magnitude of `width` bits can give
Choice nearest(double t, int width, int step, int p, int q) {
    const unsigned top = (1u << width) - 1, m = (unsigned)std::min<double>(top, std::floor(std::fabs(t) / step + 0.5));
    Choice best{0, 0, (double)p};
    if (std::fabs(t + q) < std::fabs(t - p)) best = {1, 0, -(double)q};
    if (m) {
        const double v = (t < 0 ? -1.0 : 1.0) * m * step;
        if (std::fabs(t - v) < std::fabs(t - best.got)) best = {t < 0 ? 1u : 0u, m, v};
    }
    return best;
}

double sq(double x) { return x * x; }

// Writes the block with these widths; returns the squared error of its n coefficients.
double build(const double* t, bool luma, const Fields& f, BlockBits& b) {
    double err = 0;
    b.n = 0;
    auto group = [&](int first, int count, int wa, int wb, int step, int p, int q) {
        if (!(wa | wb)) {
            for (int i = 0; i < count; i++) err += sq(t[first + i]);
            return;
        }
        Choice c[8];
        for (int i = 0; i < count; i++) {
            c[i] = nearest(t[first + i], i < count / 2 ? wa : wb, step, p, q);
            err += sq(t[first + i] - c[i].got);
        }
        for (int i = 0; i < count; i++) b.put(c[i].neg, 1);
        for (int i = 0; i < count; i++) b.put(c[i].mag, i < count / 2 ? wa : wb);
    };
    auto head = [&](int code, int meanStep, int step, int p, int q) {
        const int L = kLw[code] / 10, w = kLw[code] % 10;
        Choice c[4];
        c[0] = nearest(t[0], L, meanStep, 0, 0);
        for (int k = 1; k < 4; k++) c[k] = nearest(t[k], w, step, p, q);
        for (int k = 0; k < 4; k++) err += sq(t[k] - c[k].got);
        for (int k = 0; k < 4; k++) b.put(c[k].neg, 1);
        b.put(c[0].mag, L);
        for (int k = 1; k < 4; k++) b.put(c[k].mag, w);
    };
    if (luma) {
        const int w4 = f.f[1], a = kTwo[f.f[2]] / 10, c = kTwo[f.f[2]] % 10, w12 = f.f[3], w16 = f.f[4], w24 = f.f[5];
        b.put((unsigned)f.f[0], 6); b.put((unsigned)w4, 3); b.put((unsigned)f.f[2], 4); b.put((unsigned)w12, 3); b.put((unsigned)w16, 3); b.put((unsigned)w24, 2);
        head(f.f[0], 1024, 1024, 384, 512);
        group(4, 4, w4, w4, 2048, 768, 1024);
        group(8, 4, a, c, b.n > 64 ? 4096 : 2048, 768, 1024);
        group(12, 4, w12, w12, b.n > 64 ? 4096 : 2048, 768, 1024);
        group(16, 8, w16, w16, b.n > 64 ? 3072 : b.n > 48 ? 1536 : 768, 0, 0);
        group(24, 8, w24, w24, 768, 0, 0);
    } else {
        b.put((unsigned)f.f[0], 5); b.put((unsigned)f.f[1], 3); b.put((unsigned)f.f[2], 2);
        if (f.f[0]) head(f.f[0], 256, 160, 60, 80);
        else for (int k = 0; k < 4; k++) err += sq(t[k]);
        group(4, 4, f.f[1], f.f[1], 80, 20, 40);
        group(8, 8, f.f[2], f.f[2], 40, 0, 0);
    }
    return err;
}

// Greedy: from the best block with a mean alone, change the one width that buys the most error for each bit more, until nothing helps.
void encodeBlock(const double* t, bool luma, uint8_t* cell, int cells) {
    const int cap = 4 * cells, fields = luma ? 6 : 3;
    const int luLimit[6] = {64, 8, 16, 8, 8, 4}, chLimit[3] = {32, 8, 4};
    const int* limit = luma ? luLimit : chLimit;
    BlockBits b;
    Fields best{};
    double bestErr = build(t, luma, best, b);
    int bestBits = b.n;
    for (int code = 1; code < limit[0]; code++) {
        if (kLw[code] % 10) continue;
        Fields f{};
        f.f[0] = code;
        const double e = build(t, luma, f, b);
        if (b.n <= cap && e < bestErr) { bestErr = e; best = f; bestBits = b.n; }
    }
    for (;;) {
        Fields next = best;
        double nextErr = bestErr, gain = 0;
        int nextBits = bestBits;
        for (int i = 0; i < fields; i++)
            for (int v = 0; v < limit[i]; v++) {
                Fields f = best;
                f.f[i] = v;
                const double e = build(t, luma, f, b);
                if (b.n > cap || e >= bestErr) continue;
                const double g = (bestErr - e) / std::max(0.5, (double)(b.n - bestBits));
                if (g > gain) { gain = g; next = f; nextErr = e; nextBits = b.n; }
            }
        if (gain <= 0) break;
        best = next; bestErr = nextErr; bestBits = nextBits;
    }
    build(t, luma, best, b);
    for (int i = b.n; i < cap; i++) b.bit[i] = 0;
    for (int i = 0; i < cells; i++)
        cell[i] = (uint8_t)(b.bit[2 * i] | (b.bit[2 * i + 1] << 1) | (b.bit[2 * cells + 2 * i] << 2) | (b.bit[2 * cells + 2 * i + 1] << 3));
}

// Forward DCT of the 8 x 8 block of (pixel - 128), in zigzag order (walked along the diagonals), times scale.
void transform(const double in[64], double scale, double* out, int count) {
    static const std::vector<double> cosine = [] {
        std::vector<double> c(64);
        const double pi = std::acos(-1.0);
        for (int k = 0; k < 8; k++)
            for (int n = 0; n < 8; n++) c[k * 8 + n] = std::sqrt((k ? 2.0 : 1.0) / 8) * std::cos(pi * (n + 0.5) * k / 8);
        return c;
    }();
    int i = 0;
    for (int d = 0; i < count; d++)
        for (int s = 0; s <= d && i < count; s++) {
            const int row = (d & 1) ? s : d - s, col = d - row;
            if (row > 7 || col > 7) continue;
            double v = 0;
            for (int y = 0; y < 8; y++)
                for (int x = 0; x < 8; x++) v += in[y * 8 + x] * cosine[row * 8 + y] * cosine[col * 8 + x];
            out[i++] = v * scale;
        }
}

} // namespace

std::vector<uint8_t> encodePicture(const PictureShape& shape, const PicturePlanes& p) {
    if (!shape.valid() || p.width != shape.width() || p.height != shape.height()) return {};
    std::vector<uint8_t> cells(shape.cells());
    encodeArea(shape, p, 0, 0, p.width, p.height, cells);
    return cells;
}

void encodeArea(const PictureShape& shape, const PicturePlanes& p, int left, int top, int right, int bottom, std::vector<uint8_t>& cells) {
    if (!shape.valid() || p.width != shape.width() || p.height != shape.height() || cells.size() != shape.cells()) return;
    const int cl = shape.lumaCells(), cc = shape.chromaCells();
    for (size_t u = 0; u < shape.units(); u++) {
        const int ux = (int)(u % (size_t)shape.unitsAcross), uy = (int)(u / (size_t)shape.unitsAcross);
        if (ux * 16 >= right || ux * 16 + 16 <= left || uy * 8 >= bottom || uy * 8 + 8 <= top) continue;
        uint8_t* out = cells.data() + u * (size_t)shape.cellsPerUnit;
        for (int blk = 0; blk < 4; blk++) {
            const bool luma = blk < 2;
            const uint8_t* plane = luma ? p.y.data() : blk == 2 ? p.cb.data() : p.cr.data();
            const int stride = luma ? p.width : p.width / 2, x0 = luma ? ux * 16 + blk * 8 : ux * 8;
            double px[64], t[32];
            for (int y = 0; y < 8; y++)
                for (int x = 0; x < 8; x++) px[y * 8 + x] = plane[(size_t)(uy * 8 + y) * (size_t)stride + (size_t)(x0 + x)] - 128.0;
            transform(px, luma ? 24576.0 / 128 : 1920.0 / 127, t, luma ? 32 : 16);
            encodeBlock(t, luma, out, luma ? cl : cc);
            out += luma ? cl : cc;
        }
    }
}

PicturePlanes testPicture(int width, int height, uint32_t seed) {
    PicturePlanes p;
    p.black(width, height);
    uint32_t s = seed * 2654435761u + 1;
    auto rnd = [&s] { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (int)(s >> 24); };
    for (int y = 0; y < height; y++)
        for (int x = 0; x < width; x++) {
            const double fx = (double)x / width, fy = (double)y / height;
            double v = 40 + 140 * fx + 40 * fy;                                                  // gradient
            if (std::hypot(fx - 0.3, fy - 0.4) < 0.18) v = 225;                                  // a disc
            if (fx > 0.55 && fx < 0.85 && fy > 0.15 && fy < 0.45) v = 35 + 20 * std::sin(x * 0.7);   // a striped box
            v += (fy > 0.6 ? (rnd() - 128) * 0.18 : (rnd() - 128) * 0.02) + 12 * std::sin(x * 0.11 + y * 0.17);
            p.y[(size_t)y * (size_t)width + (size_t)x] = (uint8_t)std::clamp(v, 0.0, 255.0);
        }
    for (int y = 0; y < height; y++)
        for (int x = 0; x < width / 2; x++) {
            const double fx = 2.0 * x / width, fy = (double)y / height;
            double cb = 128 + 70 * (fx - 0.5), cr = 128 + 70 * (fy - 0.5);
            if (fy > 0.65 && fx < 0.5) { cb = 84; cr = 200; }                                    // a colour patch
            const size_t i = (size_t)y * (size_t)(width / 2) + (size_t)x;
            p.cb[i] = (uint8_t)std::clamp(cb + (rnd() - 128) * 0.02, 0.0, 255.0);
            p.cr[i] = (uint8_t)std::clamp(cr + (rnd() - 128) * 0.02, 0.0, 255.0);
        }
    return p;
}

} // namespace hdzero
} // namespace dect2
