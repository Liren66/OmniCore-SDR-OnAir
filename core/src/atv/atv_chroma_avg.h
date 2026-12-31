// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV: noise reduction of the colour difference signals in the parts of the picture that do not move. Each pixel is compared with the
// same pixel one frame earlier (luminance, which is much stronger than the chrominance); where it has not changed, the chrominance is averaged
// over time (a recursive filter) and a little with the rows above and below. Where it has changed, the chrominance passes unchanged, so moving
// edges are never smeared. Colour noise in a static picture falls by 6 to 9 dB.
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace dect2 {

namespace atvchroma {

// y[x] becomes (cY - yraw[x]) * ky - ko; d[x] = how far it moved
DECT2_SIMD_BODY void lumaStepBody(const float* __restrict yraw, float cY, float ky, float ko, float* __restrict y, float* __restrict d, int W) {
    for (int x = 0; x < W; x++) { const float n = (cY - yraw[x]) * ky - ko; d[x] = std::fabs(n - y[x]); y[x] = n; }
}
DECT2_AVX2_DISPATCH(inline void, lumaStep, (const float* yraw, float cY, float ky, float ko, float* y, float* d, int W), (yraw, cY, ky, ko, y, d, W))

constexpr int kHalf = 4;                     // the mean reaches 4 pixels to either side

// o[x] = the mean of d[x - 4 .. x + 4]; at the ends of the row, of those that exist. p: room for W values
DECT2_SIMD_BODY void mean9Body(const float* __restrict d, float* __restrict p, float* __restrict o, int W) {
    for (int x = 0; x < W; x++) {
        if (x == kHalf && W > 2 * kHalf) x = W - kHalf;                  // the middle is done below
        const int a = std::max(0, x - kHalf), b = std::min(W - 1, x + kHalf);
        float s = 0;
        for (int k = a; k <= b; k++) s += d[k];
        o[x] = s / (float)(b - a + 1);
    }
    if (W <= 2 * kHalf) return;
    for (int x = 0; x + 3 < W; x++) p[x] = (d[x] + d[x + 1]) + (d[x + 2] + d[x + 3]);
    for (int x = 0; x < W - 2 * kHalf; x++) o[x + kHalf] = ((p[x] + p[x + 4]) + d[x + 8]) * (1.f / 9.f);
}
DECT2_AVX2_DISPATCH(inline void, mean9, (const float* d, float* p, float* o, int W), (d, p, o, W))

DECT2_SIMD_BODY int countBelowBody(const float* v, int n, float t) {
    int32_t c = 0;
    for (int i = 0; i < n; i++) c += v[i] < t ? 1 : 0;
    return c;
}
DECT2_AVX2_DISPATCH(inline int, countBelow, (const float* v, int n, float t), (v, n, t))

// The values of v with lo <= v < hi, in order, to o (room for n + 1); returns how many. They are few and lie together: a group of eight without one is passed over.
DECT2_SIMD_BODY int pickBetweenBody(const float* v, int n, float lo, float hi, float* o) {
    typedef float V4 __attribute__((vector_size(16)));
    typedef int32_t I4 __attribute__((vector_size(16)));
    int m = 0, i = 0;
    for (; i + 8 <= n; i += 8) {
        V4 a, b;
        std::memcpy(&a, v + i, sizeof a); std::memcpy(&b, v + i + 4, sizeof b);
        const I4 in = ((I4)(a >= lo) & (I4)(a < hi)) | ((I4)(b >= lo) & (I4)(b < hi));
        uint64_t w[2];
        std::memcpy(w, &in, sizeof w);
        if (!(w[0] | w[1])) continue;
        for (int j = i; j < i + 8; j++) { const float x = v[j]; o[m] = x; m += (int)(x >= lo) & (int)(x < hi); }
    }
    for (; i < n; i++) { const float x = v[i]; o[m] = x; m += (int)(x >= lo) & (int)(x < hi); }
    return m;
}
DECT2_AVX2_DISPATCH(inline int, pickBetween, (const float* v, int n, float lo, float hi, float* o), (v, n, lo, hi, o))

// The value std::nth_element puts at place k (0 <= k < n) of v[0 .. n), which are not negative. `guess` is a value near it (the one of the row
// before): the place is closed in from there by counting, which is a vector loop, and only the few values left are sorted out. The result does not
// depend on the guess. Values that are not numbers count as larger than all others. tmp: room for n + 1 values.
inline float nthNear(const float* v, int n, int k, float guess, float* tmp) {
    const float inf = std::numeric_limits<float>::infinity();
    float lo = 0.f, hi = inf;                // lo <= the value < hi
    int cLo = 0, cHi = n;                    // how many are below lo, below hi
    if (guess > 0.f && guess < 1e30f) {
        float t = guess, step = 0.04f;
        for (int i = 0; i < 14 && cHi - cLo > 24; i++) {
            const int c = countBelow(v, n, t);
            if (c <= k) { lo = t; cLo = c; } else { hi = t; cHi = c; }
            if (hi == inf) { t = lo * (1.f + step); step *= 3.f; }
            else if (lo == 0.f) { t = hi / (1.f + step); step *= 3.f; }
            else t = lo + (hi - lo) * std::min(0.9f, std::max(0.1f, ((float)(k - cLo) + 0.5f) / (float)(cHi - cLo)));
            if (!(t > lo && t < hi)) break;  // nothing between the two
        }
    }
    const int m = pickBetween(v, n, lo, hi, tmp);
    if (k - cLo >= m) return inf;            // only when values are not numbers or infinite
    std::nth_element(tmp, tmp + (k - cLo), tmp + m);
    return tmp[k - cLo];
}

// The recursive average of one colour difference pair, and with `Nb` a little of the rows above (ua, va) and below (ub, vb).
template <bool Nb>
DECT2_SIMD_BODY void blendBody(const float* __restrict sm, float thr, float* __restrict u, float* __restrict v, const float* __restrict ua, const float* __restrict ub,
                               const float* __restrict va, const float* __restrict vb, float* __restrict cu, float* __restrict cv, int W) {
    typedef float V4 __attribute__((vector_size(16)));
    const float it = 1.f / thr;
    int x = 0;
    for (; x + 4 <= W; x += 4) {             // the loop below, four at a time (the compiler gives up on so many arrays)
        const auto get = [x](const float* p) __attribute__((always_inline)) { V4 r; std::memcpy(&r, p + x, sizeof r); return r; };
        const auto put = [x](float* p, V4 r) __attribute__((always_inline)) { std::memcpy(p + x, &r, sizeof r); };
        const V4 zero = {}, one = zero + 1.f;
        V4 s = 2.f - get(sm) * it;
        s = s > zero ? s : zero; s = s < one ? s : one;
        const V4 k = 1.f - 0.62f * s, u0 = get(u), v0 = get(v), nu = u0 + k * (get(cu) - u0), nv = v0 + k * (get(cv) - v0);
        put(u, nu); put(v, nv);
        if constexpr (Nb) {
            const V4 w = 0.25f * s, c = 1.f - 2.f * w;
            put(cu, c * nu + w * (get(ua) + get(ub)));
            put(cv, c * nv + w * (get(va) + get(vb)));
        } else { put(cu, nu); put(cv, nv); }
    }
    for (; x < W; x++) {
        const float s = std::min(1.f, std::max(0.f, 2.f - sm[x] * it));                 // 1 = static, 0 = moving
        const float k = 1.f - 0.62f * s;                                                // weight of the new value
        const float nu = u[x] + k * (cu[x] - u[x]), nv = v[x] + k * (cv[x] - v[x]);
        u[x] = nu; v[x] = nv;
        if constexpr (Nb) {
            const float w = 0.25f * s;
            cu[x] = (1.f - 2.f * w) * nu + w * (ua[x] + ub[x]);
            cv[x] = (1.f - 2.f * w) * nv + w * (va[x] + vb[x]);
        } else { cu[x] = nu; cv[x] = nv; }
    }
}
DECT2_SIMD_BODY void blendRowBody(const float* sm, float thr, float* u, float* v, const float* ua, const float* ub, const float* va, const float* vb, float* cu, float* cv, int W, bool nb) {
    if (nb) blendBody<true>(sm, thr, u, v, ua, ub, va, vb, cu, cv, W);
    else blendBody<false>(sm, thr, u, v, ua, ub, va, vb, cu, cv, W);
}
DECT2_AVX2_DISPATCH(inline void, blendRow, (const float* sm, float thr, float* u, float* v, const float* ua, const float* ub, const float* va, const float* vb, float* cu, float* cv, int W, bool nb),
                    (sm, thr, u, v, ua, ub, va, vb, cu, cv, W, nb))

} // namespace atvchroma

class AtvChromaAvg {
public:
    void reset() { W_ = 0; u_.clear(); v_.clear(); y_.clear(); stamp_.clear(); }

    // One row. yraw: raw luminance samples at the pixels (the picture is Y = (cY - yraw) * ky - ko); cu, cv: the colour difference of the row, W
    // values, changed in place. `stamp` counts lines and says how old the stored rows are.
    void apply(uint64_t stamp, int row, int W, const float* yraw, float cY, float ky, float ko, float* cu, float* cv) {
        if (W <= 0 || row < 0 || row > 4096) return;
        if (W != W_) { reset(); W_ = W; }
        const size_t need = (size_t)(row + 2);
        if (stamp_.size() < need) { stamp_.resize(need, 0); u_.resize(need * (size_t)W, 0.f); v_.resize(need * (size_t)W, 0.f); y_.resize(need * (size_t)W, 0.f); }
        const size_t o = (size_t)row * (size_t)W;
        const size_t w = (size_t)W;
        dm_.resize(w); sm_.resize(w); tmp_.resize(w + 1);
        atvchroma::lumaStep(yraw, cY, ky, ko, y_.data() + o, dm_.data(), W);
        const bool have = stamp_[(size_t)row] != 0 && stamp > stamp_[(size_t)row] && stamp - stamp_[(size_t)row] < 3000;
        float* u = u_.data() + o;
        float* v = v_.data() + o;
        if (have) {
            // the luminance change since the last frame, smoothed over 9 pixels so that noise on single pixels does not count as motion
            atvchroma::mean9(dm_.data(), tmp_.data(), sm_.data(), W);
            // the noise of the luminance, from the lower half of the changes of this row (a moving object does not raise it)
            med_ = atvchroma::nthNear(sm_.data(), W, W / 2, med_, tmp_.data());
            const float thr = 0.035f + 1.5f * med_;
            // the rows above and below (of the other field, or of the same frame) add a little in the static parts
            const bool nb = stamp_[(size_t)row + 1] != 0 && row > 0 && stamp_[(size_t)row - 1] != 0;
            const size_t up = nb ? w : 0;
            atvchroma::blendRow(sm_.data(), thr, u, v, u - up, u + up, v - up, v + up, cu, cv, W, nb);
        } else {
            std::copy(cu, cu + W, u); std::copy(cv, cv + W, v);
        }
        stamp_[(size_t)row] = stamp;
    }

private:
    int W_ = 0;
    float med_ = 0;                          // the median of the row before
    std::vector<float> u_, v_, y_, dm_, sm_, tmp_;
    std::vector<uint64_t> stamp_;
};

} // namespace dect2
