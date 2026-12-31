// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTMB constellation mapping and soft demapping (see dtmb_map.h).
#include "dect2/dtmb/dtmb_map.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace dect2::dtmb {

void mapSymbols(Mapping m, const uint8_t* bits, size_t nSym, cf32* out) {
    const QamPoint* pts = qamPoints(m);
    const int bps = bitsPerSymbol(m);
    for (size_t i = 0; i < nSym; i++) {
        int label = 0;
        for (int b = 0; b < bps; b++) label |= (bits[i * (size_t)bps + (size_t)b] & 1) << b;
        out[i] = cf32(pts[label].re, pts[label].im);
    }
}

namespace {

// levels of one axis (unit power constellation) and the label bits of each level
struct Axis {
    int bits = 0, n = 0;
    float level[8];
    uint8_t lab[8];
};

const Axis& axisOf(Mapping m) {
    static const std::array<Axis, 3> axes = [] {
        std::array<Axis, 3> a;
        const double l4[2] = {-4.5, 4.5}, l16[4] = {-6, -2, 2, 6}, l64[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
        const double norm[3] = {std::sqrt(40.5), std::sqrt(40.0), std::sqrt(42.0)};
        const double* lv[3] = {l4, l16, l64};
        for (int k = 0; k < 3; k++) {
            a[(size_t)k].bits = k + 1; a[(size_t)k].n = 1 << (k + 1);
            for (int i = 0; i < a[(size_t)k].n; i++) { a[(size_t)k].level[i] = (float)(lv[k][i] / norm[k]); a[(size_t)k].lab[i] = (uint8_t)(i ^ (i >> 1)); }
        }
        return a;
    }();
    return axes[(size_t)(m == Mapping::Qam16 ? 1 : m == Mapping::Qam64 ? 2 : 0)];
}

void axisLlr(const Axis& ax, float y, float inv, float* llr) {
    float d[8];
    for (int i = 0; i < ax.n; i++) { const float e = y - ax.level[i]; d[i] = e * e; }
    for (int b = 0; b < ax.bits; b++) {
        float d0 = std::numeric_limits<float>::max(), d1 = d0;
        for (int i = 0; i < ax.n; i++) { if ((ax.lab[i] >> b) & 1) d1 = std::min(d1, d[i]); else d0 = std::min(d0, d[i]); }
        llr[b] = (d1 - d0) * inv;
    }
}

} // namespace

void demapSymbol(Mapping m, cf32 x, float var, float* llr) {
    const float inv = 1.f / std::max(var, 1e-12f);
    if (m == Mapping::Qam32) {
        const QamPoint* pts = qamPoints(Mapping::Qam32);
        float d0[5], d1[5];
        for (int b = 0; b < 5; b++) d0[b] = d1[b] = std::numeric_limits<float>::max();
        for (int l = 0; l < 32; l++) {
            const float er = x.real() - pts[l].re, ei = x.imag() - pts[l].im;
            const float d = er * er + ei * ei;
            for (int b = 0; b < 5; b++) { float& r = ((l >> b) & 1) ? d1[b] : d0[b]; r = std::min(r, d); }
        }
        for (int b = 0; b < 5; b++) llr[b] = (d1[b] - d0[b]) * inv;
        return;
    }
    const Axis& ax = axisOf(m);
    axisLlr(ax, x.real(), inv, llr);
    axisLlr(ax, x.imag(), inv, llr + ax.bits);
}

namespace {

constexpr float kCellRange = 1.6f;                 // levels beyond +-range clamp (unit power constellations reach 1.2)
constexpr float kCellSteps = 65536 / (2 * kCellRange);
typedef float Vec4 __attribute__((vector_size(16)));
typedef int32_t Int4 __attribute__((vector_size(16)));
DECT2_SIMD_BODY Vec4 least(Vec4 a, Vec4 b) { return (Vec4)(((Int4)a & (a < b)) | ((Int4)b & ~(a < b))); }
DECT2_SIMD_BODY Vec4 most(Vec4 a, Vec4 b) { return (Vec4)(((Int4)a & (a > b)) | ((Int4)b & ~(a > b))); }
DECT2_SIMD_BODY Vec4 all(float v) { return Vec4{v, v, v, v}; }

DECT2_SIMD_BODY Int4 level(Vec4 y) { return __builtin_convertvector(least(all(65535.f), most(all(0.f), (y + kCellRange) * kCellSteps)), Int4); }
DECT2_SIMD_BODY uint32_t level(float y) { return (uint32_t)std::min(65535.f, std::max(0.f, (y + kCellRange) * kCellSteps)); }

DECT2_SIMD_BODY void packCellsBody(const cf32* x, const float* var, size_t n, SoftCell* out) {
    size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        Vec4 a, b, v;
        std::memcpy(&a, x + i, sizeof a); std::memcpy(&b, x + i + 2, sizeof b); std::memcpy(&v, var + i, sizeof v);
        const Int4 p = level(a), q = level(b);
        const Int4 xy = __builtin_shufflevector(p, q, 0, 2, 4, 6) | (__builtin_shufflevector(p, q, 1, 3, 5, 7) << 16);
        const Int4 w = (Int4)(1.f / most(v, all(1e-12f)));
        const Int4 lo = __builtin_shufflevector(xy, w, 0, 4, 1, 5), hi = __builtin_shufflevector(xy, w, 2, 6, 3, 7);
        std::memcpy(out + i, &lo, sizeof lo); std::memcpy(out + i + 2, &hi, sizeof hi);
    }
    for (; i < n; i++) {
        out[i] = SoftCell{level(x[i].real()) | (level(x[i].imag()) << 16), 1.f / std::max(var[i], 1e-12f)};
    }
}

DECT2_SIMD_BODY Vec4 above0(Vec4 z) { return (Vec4)((Int4)z & ~((Int4)z >> 31)); }   // max(z, 0)

// The max-log LLRs of an axis (axisLlr at unit variance) written out: straight pieces of the received level y, with the levels of the
// constellation at 1, 3, 5, 7 (64QAM), 2, 6 (16QAM), 4.5 (4QAM); d: four, eight and 18 times |y|. Bits: 3, 2, 1.
template <int Bits>
DECT2_SIMD_BODY void axisBits(Vec4 y, Vec4 w, Vec4* o) {
    const Int4 minus = (Int4)all(-0.f), sign = (Int4)y & minus;
    const Vec4 d = (Vec4)((Int4)y ^ sign) * (Bits == 1 ? 18.f : Bits == 2 ? 8.f : 4.f);
    Vec4 top = d;
    if constexpr (Bits == 2) { o[0] = (d - 32.f) * w; top += above0(d - 32.f); }
    if constexpr (Bits == 3) {
        const Vec4 d1 = d - 8.f, d2 = d - 16.f, m1 = above0(d1), m3 = above0(d - 24.f);
        o[0] = ((Vec4)((Int4)d2 & ~minus) - 8.f) * w;
        o[1] = (d2 + (d1 - m1) + m3) * w;
        top += m1 + above0(d2) + m3;
    }
    o[Bits - 1] = (Vec4)((Int4)(top * w) ^ sign ^ minus);
}

// n: a multiple of four
template <int Bits>
DECT2_SIMD_BODY void cellBits(const SoftCell* c, size_t n, float* llr) {
    constexpr float kPower = Bits == 1 ? 40.5f : Bits == 2 ? 40.f : 42.f;
    const float unit = std::sqrt(kPower), slope = unit / kCellSteps, start = (0.5f / kCellSteps - kCellRange) * unit;   // the middle of a step: never zero
    for (size_t i = 0; i < n; i += 4) {
        Int4 p, q;
        std::memcpy(&p, c + i, sizeof p); std::memcpy(&q, c + i + 2, sizeof q);
        const Int4 xy = __builtin_shufflevector(p, q, 0, 2, 4, 6);
        const Vec4 w = (Vec4)__builtin_shufflevector(p, q, 1, 3, 5, 7) * (1.f / kPower);
        const Vec4 x = __builtin_convertvector(xy & 0xFFFF, Vec4) * slope + start, y = __builtin_convertvector((xy >> 16) & 0xFFFF, Vec4) * slope + start;
        Vec4 b[2 * Bits], o[2 * Bits];   // by bit, by symbol
        axisBits<Bits>(x, w, b); axisBits<Bits>(y, w, b + Bits);
        if constexpr (Bits == 1) { o[0] = __builtin_shufflevector(b[0], b[1], 0, 4, 1, 5); o[1] = __builtin_shufflevector(b[0], b[1], 2, 6, 3, 7); }
        else {
            const Vec4 s = __builtin_shufflevector(b[0], b[1], 0, 4, 1, 5), t = __builtin_shufflevector(b[2], b[3], 0, 4, 1, 5);
            const Vec4 u = __builtin_shufflevector(b[0], b[1], 2, 6, 3, 7), v = __builtin_shufflevector(b[2], b[3], 2, 6, 3, 7);
            const Vec4 r0 = __builtin_shufflevector(s, t, 0, 1, 4, 5), r1 = __builtin_shufflevector(s, t, 2, 3, 6, 7);   // bits 0 to 3 of a symbol
            const Vec4 r2 = __builtin_shufflevector(u, v, 0, 1, 4, 5), r3 = __builtin_shufflevector(u, v, 2, 3, 6, 7);
            if constexpr (Bits == 2) { o[0] = r0; o[1] = r1; o[2] = r2; o[3] = r3; }
            else {
                const Vec4 e = __builtin_shufflevector(b[4], b[5], 0, 4, 1, 5), f = __builtin_shufflevector(b[4], b[5], 2, 6, 3, 7);   // bits 4 and 5
                o[0] = r0; o[1] = __builtin_shufflevector(e, r1, 0, 1, 4, 5); o[2] = __builtin_shufflevector(r1, e, 2, 3, 6, 7);
                o[3] = r2; o[4] = __builtin_shufflevector(f, r3, 0, 1, 4, 5); o[5] = __builtin_shufflevector(r3, f, 2, 3, 6, 7);
            }
        }
        std::memcpy(llr + i * 2 * Bits, o, sizeof o);
    }
}
DECT2_SIMD_BODY void axesBits(int bits, const SoftCell* c, size_t n, float* llr) {
    if (bits == 1) cellBits<1>(c, n, llr);
    else if (bits == 2) cellBits<2>(c, n, llr);
    else cellBits<3>(c, n, llr);
}
DECT2_SIMD_BODY void demapAxesBody(int bits, const SoftCell* c, size_t n, float* llr) {
    const size_t whole = n & ~(size_t)3;
    axesBits(bits, c, whole, llr);
    if (whole == n) return;
    SoftCell t[4] = {};   // the rest, with empty cells behind it
    float l[24];
    std::copy(c + whole, c + n, t);
    axesBits(bits, t, 4, l);
    std::copy(l, l + (n - whole) * (size_t)(2 * bits), llr + whole * (size_t)(2 * bits));
}
DECT2_AVX2_DISPATCH(void, demapAxes, (int bits, const SoftCell* c, size_t n, float* llr), (bits, c, n, llr))

// 32QAM: the LLRs of the five bits on a grid over the plane
constexpr int kGrid = 80;
constexpr float kGridRange = 1.5f;
struct Grid32 {
    std::vector<float> t;   // [bit][iy][ix]
    float inv;
    Grid32() : t((size_t)5 * kGrid * kGrid) {
        inv = (float)kGrid / (2 * kGridRange);
        const QamPoint* pts = qamPoints(Mapping::Qam32);
        for (int iy = 0; iy < kGrid; iy++) for (int ix = 0; ix < kGrid; ix++) {
            const float x = ((float)ix + 0.5f) / inv - kGridRange, y = ((float)iy + 0.5f) / inv - kGridRange;
            float d0[5], d1[5];
            for (int b = 0; b < 5; b++) d0[b] = d1[b] = std::numeric_limits<float>::max();
            for (int l = 0; l < 32; l++) {
                const float er = x - pts[l].re, ei = y - pts[l].im, d = er * er + ei * ei;
                for (int b = 0; b < 5; b++) { float& r = ((l >> b) & 1) ? d1[b] : d0[b]; r = std::min(r, d); }
            }
            for (int b = 0; b < 5; b++) t[((size_t)b * kGrid + (size_t)iy) * kGrid + (size_t)ix] = d1[b] - d0[b];
        }
    }
};
} // namespace

DECT2_AVX2_DISPATCH(void, packCells, (const cf32* x, const float* var, size_t n, SoftCell* out), (x, var, n, out))

void demapCells(Mapping m, const SoftCell* c, size_t n, float* llr) {
    if (m != Mapping::Qam32) { demapAxes(m == Mapping::Qam64 ? 3 : m == Mapping::Qam16 ? 2 : 1, c, n, llr); return; }
    static const Grid32 g;
    for (size_t i = 0; i < n; i++) {
        const float inv = c[i].inv;
        const float re = ((float)(c[i].xy & 0xFFFF) + 0.5f) / kCellSteps - kCellRange, im = ((float)(c[i].xy >> 16) + 0.5f) / kCellSteps - kCellRange;
        // bilinear interpolation between the cell centres
        float gx = (re + kGridRange) * g.inv - 0.5f, gy = (im + kGridRange) * g.inv - 0.5f;
        gx = std::max(0.f, std::min((float)(kGrid - 1) - 1e-3f, gx)); gy = std::max(0.f, std::min((float)(kGrid - 1) - 1e-3f, gy));
        const int ix = (int)gx, iy = (int)gy;
        const float fx = gx - (float)ix, fy = gy - (float)iy;
        float* o = llr + i * 5;
        for (int b = 0; b < 5; b++) {
            const float* tb = &g.t[(size_t)b * kGrid * kGrid];
            const float a = tb[iy * kGrid + ix], bb = tb[iy * kGrid + ix + 1], cc = tb[(iy + 1) * kGrid + ix], d = tb[(iy + 1) * kGrid + ix + 1];
            o[b] = ((a + (bb - a) * fx) * (1.f - fy) + (cc + (d - cc) * fx) * fy) * inv;
        }
    }
}

void demapBlock(Mapping m, const cf32* x, const float* var, size_t n, float* llr) {
    SoftCell c[256];
    for (size_t i = 0; i < n; i += 256) {
        const size_t k = std::min<size_t>(256, n - i);
        packCells(x + i, var + i, k, c);
        demapCells(m, c, k, llr + i * (size_t)bitsPerSymbol(m));
    }
}

double decisionError(Mapping m, const cf32* x, size_t n, size_t stride) {
    if (n == 0 || stride == 0) return 0;
    double e = 0;
    size_t cnt = 0;
    if (m == Mapping::Qam32) {
        const QamPoint* pts = qamPoints(m);
        for (size_t i = 0; i < n; i += stride * 4) {
            float best = 1e30f;
            for (int k = 0; k < 32; k++) { const float dr = x[i].real() - pts[k].re, di = x[i].imag() - pts[k].im; best = std::min(best, dr * dr + di * di); }
            e += best; cnt++;
        }
        return cnt ? e / (double)cnt : 0.0;
    }
    const Axis& ax = axisOf(m);
    // levels are equally spaced: the nearest one is found by rounding
    const float step = ax.level[1] - ax.level[0], first = ax.level[0];
    const int top = ax.n - 1;
    auto err = [&](float v) {
        const int k = std::max(0, std::min(top, (int)std::floor((v - first) / step + 0.5f)));
        const float d = v - (first + (float)k * step);
        return d * d;
    };
    for (size_t i = 0; i < n; i += stride) { e += err(x[i].real()) + err(x[i].imag()); cnt++; }
    return e / (double)cnt;
}

namespace {
struct BodyTables {
    std::array<int16_t, kSiSymbols> si;
    std::array<int16_t, kDataSymbols> data;
    BodyTables() {
        const auto& pos = siPositions();
        const auto& cm = carrierMap();
        std::array<bool, kBody> isSi{};
        for (int s = 0; s < kSiSymbols; s++) { isSi[(size_t)pos[(size_t)s]] = true; si[(size_t)s] = cm[(size_t)pos[(size_t)s]]; }
        size_t d = 0;
        for (int l = 0; l < kBody; l++) if (!isSi[(size_t)l]) data[d++] = cm[(size_t)l];
    }
};
const BodyTables& bodyTables() { static const BodyTables t; return t; }
}

const int16_t* siBins() { return bodyTables().si.data(); }
const int16_t* dataBins() { return bodyTables().data.data(); }

void splitBody(const cf32* bins, cf32* si, cf32* data) {
    const BodyTables& t = bodyTables();
    for (int i = 0; i < kSiSymbols; i++) si[i] = bins[t.si[(size_t)i]];
    for (int i = 0; i < kDataSymbols; i++) data[i] = bins[t.data[(size_t)i]];
}

} // namespace dect2::dtmb
