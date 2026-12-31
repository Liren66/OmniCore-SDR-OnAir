// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the burst receivers (rc_fsk.cpp, rc_dsm.cpp): eight spectra computed side by side, the phase steps of a filtered burst, and the
// search for a code that is followed by its complement. Four values a vector on SSE2 and NEON, eight with AVX2.
#pragma once
#include "../dsp/gfsk_block_front.h"
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2 {
namespace rclink {
namespace burstvec {

typedef float Vec4f __attribute__((vector_size(16)));
typedef int16_t Vec8s __attribute__((vector_size(16)));
typedef int16_t Vec16s __attribute__((vector_size(32)));

#define BV_LOAD(T, p) ({ T v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++
#define BV_STORE(p, v) std::memcpy((p), &(v), sizeof(v))

// Four rows of four values, in place: value c of row r becomes value r of row c
#define BV_TURN4(a, b, c, d) do { \
        const Vec4f p_ = __builtin_shufflevector(a, b, 0, 4, 1, 5), q_ = __builtin_shufflevector(a, b, 2, 6, 3, 7); \
        const Vec4f r_ = __builtin_shufflevector(c, d, 0, 4, 1, 5), s_ = __builtin_shufflevector(c, d, 2, 6, 3, 7); \
        a = __builtin_shufflevector(p_, r_, 0, 1, 4, 5); b = __builtin_shufflevector(p_, r_, 2, 3, 6, 7); \
        c = __builtin_shufflevector(q_, s_, 0, 1, 4, 5); d = __builtin_shufflevector(q_, s_, 2, 3, 6, 7); } while (0)

constexpr int kFrames = 8;   // spectra computed together

// What the spectra need, for one size
struct Plan {
    int n = 0;
    std::vector<float> win;         // n
    std::vector<float> tw;          // the turns of the radix 4 stages: 6 values for each j of each stage
    std::vector<int32_t> pos;       // bin i of the shifted spectrum (bin i - n / 2) -> where the last stage leaves it
    std::vector<float> work, pw;    // 2 n 8 values, n 8 values
    void make(int size) {
        constexpr double kPi = math::kPi;
        n = size;
        win.resize((size_t)n); pos.resize((size_t)n);
        for (int i = 0; i < n; i++) win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2.0 * kPi * (i + 0.5) / n));
        tw.clear();
        for (int len = n; len >= 4; len /= 4)
            for (int j = 0; j < len / 4; j++)
                for (int m = 1; m <= 3; m++) { const double a = -2.0 * kPi * m * j / len; tw.push_back((float)std::cos(a)); tw.push_back((float)std::sin(a)); }
        for (int p = 0; p < n; p++) {
            int bin = 0, mult = 1, at = p, len = n;
            for (; len >= 4; len /= 4) { bin += at / (len / 4) * mult; at %= len / 4; mult *= 4; }
            if (len == 2) bin += at * mult;
            pos[(size_t)((bin + n / 2) % n)] = p;
        }
        work.assign((size_t)(2 * n * kFrames), 0.f); pw.assign((size_t)(n * kFrames), 0.f);
    }
};

// The spectra of eight frames, frame k at x + 2 hop k: power, zero frequency in the middle, smoothed over three bins (1 2 1). out: n values a frame.
template <class V> DECT2_SIMD_BODY void spectraBody(const float* __restrict x, int hop, int n, const float* __restrict win, const float* __restrict twid,
                                                    const int32_t* __restrict pos, float* __restrict w, float* __restrict pw, float* __restrict out) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (int g = 0; g < kFrames; g += L) {
        // sample i of the frames: L real parts at w[2 i L], L imaginary parts behind them
        for (int h = 0; h < L; h += 4) {
            const float *x0 = x + 2 * (size_t)hop * (size_t)(g + h), *x1 = x0 + 2 * hop, *x2 = x1 + 2 * hop, *x3 = x2 + 2 * hop;
            for (int i = 0; i < n; i += 2) {
                Vec4f a = BV_LOAD(Vec4f, x0 + 2 * i), b = BV_LOAD(Vec4f, x1 + 2 * i), c = BV_LOAD(Vec4f, x2 + 2 * i), d = BV_LOAD(Vec4f, x3 + 2 * i);
                BV_TURN4(a, b, c, d);
                a *= win[i]; b *= win[i]; c *= win[i + 1]; d *= win[i + 1];
                float* o = w + 2 * i * L + h;
                BV_STORE(o, a); BV_STORE(o + L, b); BV_STORE(o + 2 * L, c); BV_STORE(o + 3 * L, d);
            }
        }
        const float* t = twid;
        int len = n;
        for (; len >= 4; len /= 4) {
            const int q = len / 4;
            for (int j = 0; j < q; j++, t += 6) {
                const float c1 = t[0], s1 = t[1], c2 = t[2], s2 = t[3], c3 = t[4], s3 = t[5];
                for (int k = j; k < n; k += len) {
                    float *a = w + 2 * L * k, *b = a + 2 * L * q, *c = b + 2 * L * q, *d = c + 2 * L * q;
                    const V ar = BV_LOAD(V, a), ai = BV_LOAD(V, a + L), br = BV_LOAD(V, b), bi = BV_LOAD(V, b + L);
                    const V cr = BV_LOAD(V, c), ci = BV_LOAD(V, c + L), dr = BV_LOAD(V, d), di = BV_LOAD(V, d + L);
                    const V er = ar + cr, ei = ai + ci, fr = ar - cr, fi = ai - ci, gr = br + dr, gi = bi + di, hr = bi - di, hi = dr - br;   // h = -i (b - d)
                    const V y0r = er + gr, y0i = ei + gi, y2r = er - gr, y2i = ei - gi, y1r = fr + hr, y1i = fi + hi, y3r = fr - hr, y3i = fi - hi;
                    const V o1r = y1r * c1 - y1i * s1, o1i = y1r * s1 + y1i * c1;
                    const V o2r = y2r * c2 - y2i * s2, o2i = y2r * s2 + y2i * c2;
                    const V o3r = y3r * c3 - y3i * s3, o3i = y3r * s3 + y3i * c3;
                    BV_STORE(a, y0r); BV_STORE(a + L, y0i); BV_STORE(b, o1r); BV_STORE(b + L, o1i);
                    BV_STORE(c, o2r); BV_STORE(c + L, o2i); BV_STORE(d, o3r); BV_STORE(d + L, o3i);
                }
            }
        }
        if (len == 2)
            for (int k = 0; k < n; k += 2) {
                float *a = w + 2 * L * k, *b = a + 2 * L;
                const V ar = BV_LOAD(V, a), ai = BV_LOAD(V, a + L), br = BV_LOAD(V, b), bi = BV_LOAD(V, b + L);
                const V sr = ar + br, si = ai + bi, dr = ar - br, di = ai - bi;
                BV_STORE(a, sr); BV_STORE(a + L, si); BV_STORE(b, dr); BV_STORE(b + L, di);
            }
        for (int i = 0; i < n; i++) {
            const float* a = w + 2 * L * pos[i];
            const V r = BV_LOAD(V, a), m = BV_LOAD(V, a + L), p = r * r + m * m;
            BV_STORE(pw + i * L, p);
        }
        // smoothed in place: `prev` keeps the value before it was overwritten
        const V first = BV_LOAD(V, pw);
        V prev = BV_LOAD(V, pw + (n - 1) * L), cur = first;
        for (int i = 0; i < n; i++) {
            const V next = i + 1 < n ? BV_LOAD(V, pw + (i + 1) * L) : first;
            const V s = (prev + 2.f * cur + next) * 0.25f;
            BV_STORE(pw + i * L, s);
            prev = cur; cur = next;
        }
        for (int h = 0; h < L; h += 4) {
            float* o = out + (size_t)n * (size_t)(g + h);
            for (int i = 0; i < n; i += 4) {
                const float* s = pw + i * L + h;
                Vec4f a = BV_LOAD(Vec4f, s), b = BV_LOAD(Vec4f, s + L), c = BV_LOAD(Vec4f, s + 2 * L), d = BV_LOAD(Vec4f, s + 3 * L);
                BV_TURN4(a, b, c, d);
                BV_STORE(o + i, a); BV_STORE(o + n + i, b); BV_STORE(o + 2 * n + i, c); BV_STORE(o + 3 * n + i, d);
            }
        }
    }
}

// true when a value is above thr times its floor
template <class V> DECT2_SIMD_BODY bool anyLitBody(const float* s, const float* floor, float thr, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    V most = BV_LOAD(V, s) - thr * BV_LOAD(V, floor);
    for (int i = L; i < n; i += L) { const V d = BV_LOAD(V, s + i) - thr * BV_LOAD(V, floor + i); most = d > most ? d : most; }
    float t[L];
    BV_STORE(t, most);
    for (float v : t) if (v > 0) return true;
    return false;
}

// The noise floor follows slowly, and only where nothing is lit up; under a constant carrier it creeps up to it
template <class V> DECT2_SIMD_BODY void followBody(const float* s, float* floor, float thr, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (int i = 0; i < n; i += L) {
        const V v = BV_LOAD(V, s + i), f = BV_LOAD(V, floor + i);
        const V o = v <= thr * f ? f + 0.02f * (v - f) : f * 1.002f;
        BV_STORE(floor + i, o);
    }
}

// out[i] = the phase of sample i + 1 times the conjugate of sample i, within 1e-4 rad
template <class V> DECT2_SIMD_BODY void stepsBody(const float* re, const float* im, float* out, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    const V zero = {}, tiny = zero + 1e-37f, half = zero + 1.57079632679f, whole = zero + 3.14159265359f;
    for (int i = 0; i < n; i += L) {   // the caller leaves room behind the last value
        const V ar = BV_LOAD(V, re + i), ai = BV_LOAD(V, im + i), br = BV_LOAD(V, re + i + 1), bi = BV_LOAD(V, im + i + 1);
        const V x = br * ar + bi * ai, y = bi * ar - br * ai;
        const V ax = x < zero ? -x : x, ay = y < zero ? -y : y;
        const V mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        const V a = mn / (mx > tiny ? mx : tiny), s = a * a;
        V r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
        r = ay > ax ? half - r : r;
        r = x < zero ? whole - r : r;
        r = y < zero ? -r : r;
        BV_STORE(out + i, r);
    }
}

// differ[p] for p < n (a multiple of 16) = how many of the 64 chips i of the code at place p are on the other side of mid[p] than chip i + 64.
// b[p] is the mean over the chip that starts at sample p, chip i starts at[i] samples after the code.
template <class V> DECT2_SIMD_BODY void complementBody(const int16_t* b, const int16_t* mid, const int32_t* at, int16_t* differ, int n) {
    constexpr int L = sizeof(V) / sizeof(int16_t);
    for (int p = 0; p < n; p += 2 * L) {
        const V m0 = BV_LOAD(V, mid + p), m1 = BV_LOAD(V, mid + p + L);
        V c0 = {}, c1 = {};
        for (int i = 0; i < 64; i++) {
            const int16_t *u = b + p + at[i], *v = b + p + at[i + 64];
            c0 -= (V)(BV_LOAD(V, u) > m0) ^ (V)(BV_LOAD(V, v) > m0);
            c1 -= (V)(BV_LOAD(V, u + L) > m1) ^ (V)(BV_LOAD(V, v + L) > m1);
        }
        BV_STORE(differ + p, c0); BV_STORE(differ + p + L, c1);
    }
}

#ifdef DECT2_X86_DISPATCH
#define BV_DISPATCH(ret, name, W, N, params, args) \
    DECT2_AVX2_TARGET inline ret name##Avx2 params { return name##Body<W> args; } \
    inline ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<N> args; }
#else
#define BV_DISPATCH(ret, name, W, N, params, args) inline ret name params { return name##Body<N> args; }
#endif
BV_DISPATCH(void, spectra, Vec8f, Vec4f, (const float* x, int hop, int n, const float* win, const float* tw, const int32_t* pos, float* w, float* pw, float* out), (x, hop, n, win, tw, pos, w, pw, out))
BV_DISPATCH(bool, anyLit, Vec8f, Vec4f, (const float* s, const float* floor, float thr, int n), (s, floor, thr, n))
BV_DISPATCH(void, follow, Vec8f, Vec4f, (const float* s, float* floor, float thr, int n), (s, floor, thr, n))
BV_DISPATCH(void, steps, Vec8f, Vec4f, (const float* re, const float* im, float* out, int n), (re, im, out, n))
BV_DISPATCH(void, complement, Vec16s, Vec8s, (const int16_t* b, const int16_t* mid, const int32_t* at, int16_t* differ, int n), (b, mid, at, differ, n))
#undef BV_DISPATCH
#undef BV_LOAD
#undef BV_STORE
#undef BV_TURN4

} // namespace burstvec
} // namespace rclink
} // namespace dect2
