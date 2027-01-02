// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV receiver: the loops that make the pixels of a line, four floats at a time (a picture has some ten million pixels a second).
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace atvpix {

typedef float V4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));

#define ATV_V4_LOAD(v, p) std::memcpy(&(v), (p), sizeof(::dect2::atvpix::V4))
#define ATV_V4_STORE(p, v) std::memcpy((p), &(v), sizeof(::dect2::atvpix::V4))

// (a0 + a1, a2 + a3, b0 + b1, b2 + b3)
DECT2_SIMD_BODY V4 pairs(V4 a, V4 b) { return __builtin_shufflevector(a, b, 0, 2, 4, 6) + __builtin_shufflevector(a, b, 1, 3, 5, 7); }

// o[x] = the eight-tap kernel for the fraction of position pos0 + x step, over lp around it. kt holds phases + 1 kernels of eight taps.
DECT2_SIMD_BODY void resampleBody(const float* lp, const float* kt, int phases, float pos0, float step, int W, float* o) {
    const V4 ph = V4{} + (float)phases, lane = {0.f, 1.f, 2.f, 3.f};
    for (int x = 0; x < W; x += 4) {
        const V4 pos = pos0 + ((float)x + lane) * step;
        const I4 i0 = __builtin_convertvector(pos, I4);
        const I4 kv = __builtin_convertvector((pos - __builtin_convertvector(i0, V4)) * ph + 0.5f, I4) * 8;
        int32_t at[4], ka[4];
        std::memcpy(at, &i0, sizeof at); std::memcpy(ka, &kv, sizeof ka);
        const int m = std::min(4, W - x);
        V4 s[4] = {};
        for (int l = 0; l < m; l++) {
            const float *k = kt + ka[l], *q = lp + at[l] - 3;
            V4 k0, k1, q0, q1;
            ATV_V4_LOAD(k0, k); ATV_V4_LOAD(k1, k + 4); ATV_V4_LOAD(q0, q); ATV_V4_LOAD(q1, q + 4);
            s[l] = k0 * q0 + k1 * q1;
        }
        const V4 r = pairs(pairs(s[0], s[1]), pairs(s[2], s[3]));
        std::memcpy(o + x, &r, (size_t)m * sizeof(float));
    }
}
DECT2_AVX2_DISPATCH(inline void, resample, (const float* lp, const float* kt, int phases, float pos0, float step, int W, float* o), (lp, kt, phases, pos0, step, W, o))

constexpr int kCubicPhases = 256;

// The four cubic weights for every fraction n / kCubicPhases
struct CubicTable {
    float w[(kCubicPhases + 1) * 4];
    CubicTable() {
        for (int n = 0; n <= kCubicPhases; n++) {
            const float f = (float)n / kCubicPhases, f2 = f * f, f3 = f2 * f;
            w[4 * n] = -0.5f * f3 + f2 - 0.5f * f; w[4 * n + 1] = 1.5f * f3 - 2.5f * f2 + 1.f;
            w[4 * n + 2] = -1.5f * f3 + 2.f * f2 + 0.5f * f; w[4 * n + 3] = 0.5f * f3 - 0.5f * f2;
        }
    }
};
inline const float* cubicTable() { static const CubicTable t; return t.w; }

// oa[j], ob[j] = a and b (nz >= 4 values each) at position p0 + min(2 j, last) step, times ga and gb. Room for n rounded up to a multiple of 4.
DECT2_SIMD_BODY void cubicBody(const float* a, const float* b, int nz, const float* kt, float p0, float step, int last, int n, float ga, float gb, float* oa, float* ob) {
    const V4 lane = {0.f, 2.f, 4.f, 6.f}, top = V4{} + (float)last;
    for (int j = 0; j < n; j += 4) {
        V4 x = (float)(2 * j) + lane;
        x = x < top ? x : top;
        const V4 pos = p0 + x * step;
        const I4 i0 = __builtin_convertvector(pos, I4);
        const I4 pv = __builtin_convertvector((pos - __builtin_convertvector(i0, V4)) * (float)kCubicPhases + 0.5f, I4);
        int32_t at[4], ph[4];
        std::memcpy(at, &i0, sizeof at); std::memcpy(ph, &pv, sizeof ph);
        V4 s[4], t[4];
        for (int l = 0; l < 4; l++) {
            const int i = std::min(std::max(at[l] - 1, 0), nz - 4);
            V4 w, u, v;
            ATV_V4_LOAD(w, kt + 4 * std::min(std::max(ph[l], 0), kCubicPhases)); ATV_V4_LOAD(u, a + i); ATV_V4_LOAD(v, b + i);
            s[l] = w * u; t[l] = w * v;
        }
        const V4 r = pairs(pairs(s[0], s[1]), pairs(s[2], s[3])) * ga, i = pairs(pairs(t[0], t[1]), pairs(t[2], t[3])) * gb;
        ATV_V4_STORE(oa + j, r); ATV_V4_STORE(ob + j, i);
    }
}
DECT2_AVX2_DISPATCH(inline void, cubic, (const float* a, const float* b, int nz, const float* kt, float p0, float step, int last, int n, float ga, float gb, float* oa, float* ob),
                    (a, b, nz, kt, p0, step, last, n, ga, gb, oa, ob))

// o[2 j] = e[j], and between two of them their mean; n values of e make 2 n - 1
DECT2_SIMD_BODY void spreadBody(const float* e, int n, float* o) {
    int j = 0;
    for (; j + 5 <= n; j += 4) {
        V4 a, b;
        ATV_V4_LOAD(a, e + j); ATV_V4_LOAD(b, e + j + 1);
        const V4 m = 0.5f * (a + b), lo = __builtin_shufflevector(a, m, 0, 4, 1, 5), hi = __builtin_shufflevector(a, m, 2, 6, 3, 7);
        ATV_V4_STORE(o + 2 * j, lo); ATV_V4_STORE(o + 2 * j + 4, hi);
    }
    for (; j < n; j++) { o[2 * j] = e[j]; if (j + 1 < n) o[2 * j + 1] = 0.5f * (e[j] + e[j + 1]); }
}
DECT2_AVX2_DISPATCH(inline void, spread, (const float* e, int n, float* o), (e, n, o))

DECT2_SIMD_BODY I4 byteOf(V4 v) {                            // 0 .. 255 from a value already times 255 and rounded up by a half; not a number gives 0
    v = v > 0.f ? v : V4{};
    v = v < 255.f ? v : V4{} + 255.f;
    return __builtin_convertvector(v, I4);
}

// One colour line to RGBA: luminance (cY - y) ky - ko, the mean of this line's and the line before's chrominance times gsat, the hue rotation (hc, hs),
// the BT.470 matrix. Returns the highest luminance of the line, or 0.
DECT2_SIMD_BODY float colourRowBody(const float* y, const float* cu, const float* cv, const float* pu, const float* pv, float cY, float ky, float ko,
                                    float gsat, float hc, float hs, uint8_t* o, int W) {
    V4 peak = {};
    int x = 0;
    auto four = [&](int at, uint8_t* out, V4& top) __attribute__((always_inline)) {
        V4 yv, u, v, u1, v1;
        ATV_V4_LOAD(yv, y + at); ATV_V4_LOAD(u, cu + at); ATV_V4_LOAD(v, cv + at); ATV_V4_LOAD(u1, pu + at); ATV_V4_LOAD(v1, pv + at);
        const V4 Y = (cY - yv) * ky - ko;
        top = Y > top ? Y : top;
        const V4 u0 = 0.5f * (u + u1) * gsat, v0 = 0.5f * (v + v1) * gsat;
        const V4 U = u0 * hc - v0 * hs, V = u0 * hs + v0 * hc;
        const I4 r = byteOf((Y + 1.1403f * V) * 255.f + 0.5f), g = byteOf((Y - 0.3939f * U - 0.5808f * V) * 255.f + 0.5f), b = byteOf((Y + 2.0284f * U) * 255.f + 0.5f);
        const I4 px = r | (g << 8) | (b << 16) | (int32_t)0xff000000u;        // little-endian: R, G, B, A in memory
        std::memcpy(out, &px, sizeof px);
    };
    for (; x + 4 <= W; x += 4) four(x, o + 4 * x, peak);
    float wp = std::max(std::max(peak[0], peak[1]), std::max(peak[2], peak[3]));
    for (; x < W; x++) {
        const float Y = (cY - y[x]) * ky - ko;
        wp = std::max(wp, Y);
        const float u0 = 0.5f * (cu[x] + pu[x]) * gsat, v0 = 0.5f * (cv[x] + pv[x]) * gsat;
        const float U = u0 * hc - v0 * hs, V = u0 * hs + v0 * hc;
        const float r = (Y + 1.1403f * V) * 255.f + 0.5f, g = (Y - 0.3939f * U - 0.5808f * V) * 255.f + 0.5f, b = (Y + 2.0284f * U) * 255.f + 0.5f;
        o[4 * x] = (uint8_t)std::min(255.f, std::max(0.f, r));
        o[4 * x + 1] = (uint8_t)std::min(255.f, std::max(0.f, g));
        o[4 * x + 2] = (uint8_t)std::min(255.f, std::max(0.f, b));
        o[4 * x + 3] = 255;
    }
    return wp;
}
DECT2_AVX2_DISPATCH(inline float, colourRow, (const float* y, const float* cu, const float* cv, const float* pu, const float* pv, float cY, float ky, float ko, float gsat, float hc, float hs, uint8_t* o, int W), (y, cu, cv, pu, pv, cY, ky, ko, gsat, hc, hs, o, W))

// A running mean: sum += in[k] - old[k], o[k] = sum inv. o overlaps neither input. Four at a time the sums inside the group are made in the
// register, so that only one addition in four waits for the one before.
DECT2_SIMD_BODY void runMeanBody(const float* in, const float* old, float* o, size_t n, double& sum, double inv) {
    const V4 zero = {}, g = zero + (float)inv;
    double s = sum;
    size_t k = 0;
    for (; k + 4 <= n; k += 4) {
        V4 a, b;
        ATV_V4_LOAD(a, in + k); ATV_V4_LOAD(b, old + k);
        V4 d = a - b;
        d += __builtin_shufflevector(zero, d, 0, 4, 5, 6);
        d += __builtin_shufflevector(zero, d, 0, 1, 4, 5);
        const V4 r = ((float)s + d) * g;
        ATV_V4_STORE(o + k, r);
        s += (double)d[3];
    }
    for (; k < n; k++) { s += in[k] - old[k]; o[k] = (float)(s * inv); }
    sum = s;
}
DECT2_AVX2_DISPATCH(inline void, runMean, (const float* in, const float* old, float* o, size_t n, double& sum, double inv), (in, old, o, n, sum, inv))

// the first place k < n with v[k] >= t, or n
DECT2_SIMD_BODY size_t firstAtLeastBody(const float* v, size_t n, float t) {
    size_t k = 0;
    for (; k + 16 <= n; k += 16) {
        V4 a, b, c, d;
        ATV_V4_LOAD(a, v + k); ATV_V4_LOAD(b, v + k + 4); ATV_V4_LOAD(c, v + k + 8); ATV_V4_LOAD(d, v + k + 12);
        const I4 m = (I4)(a >= t) | (I4)(b >= t) | (I4)(c >= t) | (I4)(d >= t);
        uint64_t w[2];
        std::memcpy(w, &m, sizeof w);
        if (w[0] | w[1]) break;
    }
    for (; k < n; k++) if (v[k] >= t) break;
    return k;
}
DECT2_AVX2_DISPATCH(inline size_t, firstAtLeast, (const float* v, size_t n, float t), (v, n, t))

#undef ATV_V4_LOAD
#undef ATV_V4_STORE

} // namespace atvpix
} // namespace dect2
