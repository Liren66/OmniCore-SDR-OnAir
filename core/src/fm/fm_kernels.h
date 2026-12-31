// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the FM broadcast receiver (fm_rx.cpp): the channel filter, and the work on the filtered channel (level, equaliser, discriminator).
// Four values a vector on SSE2 and NEON, eight with AVX2. Behind the channel filter the signal is kept as two arrays, real and imaginary parts.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2 {
namespace fmk {

typedef float Vec4f __attribute__((vector_size(16)));
template <class V> struct IntOf;
template <> struct IntOf<Vec4f> { typedef int32_t T __attribute__((vector_size(16))); };
#ifdef DECT2_X86_DISPATCH
template <> struct IntOf<Vec8f> { typedef int32_t T __attribute__((vector_size(32))); };
#endif

#define FMK_LOAD(T, p) ({ T v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++
#define FMK_STORE(p, v) do { const auto s_ = (v); std::memcpy((p), &s_, sizeof s_); } while (0)

#define FMK_ABS(v) ((V)((I)(v) & absMask))
// p times 1 / root of p, good to 1e-5: a first guess from the bits and two of Newton's steps (sqrt() sets errno, so it goes one value at a time)
#define FMK_ROOT(o, p) do { V q_ = (V)(0x5f375a86 - ((I)(p) >> 1)); q_ *= 1.5f - 0.5f * (p) * q_ * q_; q_ *= 1.5f - 0.5f * (p) * q_ * q_; o = (p) * q_; } while (0)

#ifdef DECT2_X86_DISPATCH
#define FMK_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET inline ret name##Avx2 params { return name##Body<Vec8f> args; } \
    inline ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Vec4f> args; }
#else
#define FMK_DISPATCH(ret, name, params, args) inline ret name params { return name##Body<Vec4f> args; }
#endif

// the sum of the upper and the lower half of a wide vector; a vector of four as it is
#define FMK_FOLD(o, a) do { if constexpr (sizeof(V) == 32) { Vec4f h_[2]; std::memcpy(h_, &(a), sizeof h_); o = h_[0] + h_[1]; } else std::memcpy(&o, &(a), sizeof o); } while (0)

constexpr int kFirPad = 8;   // the channel filter takes a whole number of eight taps

// o[m] = the sum of h[k] x[m step + k] over k < len, m < n, on complex samples; h holds each tap twice, len and step count floats
template <class V> DECT2_SIMD_BODY void firBody(const float* x, size_t step, const float* h, int len, float* o, size_t n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (size_t m = 0; m < n; m += 4) {
        const size_t left = n - m;   // fewer than four outputs left: the last one again
        const float *p0 = x + m * step, *p1 = left > 1 ? p0 + step : p0, *p2 = left > 2 ? p1 + step : p1, *p3 = left > 3 ? p2 + step : p2;
        V a0 = {}, a1 = {}, a2 = {}, a3 = {}, b0 = {}, b1 = {}, b2 = {}, b3 = {};
        for (int k = 0; k < len; k += 2 * L) {
            const V c = FMK_LOAD(V, h + k), d = FMK_LOAD(V, h + k + L);
            a0 += c * FMK_LOAD(V, p0 + k); b0 += d * FMK_LOAD(V, p0 + k + L);
            a1 += c * FMK_LOAD(V, p1 + k); b1 += d * FMK_LOAD(V, p1 + k + L);
            a2 += c * FMK_LOAD(V, p2 + k); b2 += d * FMK_LOAD(V, p2 + k + L);
            a3 += c * FMK_LOAD(V, p3 + k); b3 += d * FMK_LOAD(V, p3 + k + L);
        }
        a0 += b0; a1 += b1; a2 += b2; a3 += b3;
        Vec4f s0, s1, s2, s3;
        FMK_FOLD(s0, a0); FMK_FOLD(s1, a1); FMK_FOLD(s2, a2); FMK_FOLD(s3, a3);
        const Vec4f r[2] = {__builtin_shufflevector(s0, s1, 0, 1, 4, 5) + __builtin_shufflevector(s0, s1, 2, 3, 6, 7),
                            __builtin_shufflevector(s2, s3, 0, 1, 4, 5) + __builtin_shufflevector(s2, s3, 2, 3, 6, 7)};
        std::memcpy(o + 2 * m, r, std::min<size_t>(left, 4) * 2 * sizeof(float));
    }
}
FMK_DISPATCH(void, fir, (const float* x, size_t step, const float* h, int len, float* o, size_t n), (x, step, h, len, o, n))

// a stage of the channel filter: real taps on complex samples, one output in D
class ChannelFir {
public:
    void design(const std::vector<float>& taps, int d) {
        nt_ = (taps.size() + kFirPad - 1) / kFirPad * kFirPad; d_ = (size_t)std::max(1, d);
        h_.assign(2 * nt_, 0.f);   // the last tap goes with the oldest sample; zeros in front of it
        for (size_t k = 0; k < taps.size(); k++) h_[2 * (nt_ - 1 - k)] = h_[2 * (nt_ - 1 - k) + 1] = taps[k];
        reset();
    }
    void reset() { hist_.assign(nt_ - 1, cf32(0, 0)); cnt_ = 0; }
    // out becomes the outputs
    void process(const cf32* in, size_t n, std::vector<cf32>& out) {
        const size_t base = nt_ - 1, j0 = d_ - cnt_ - 1, nout = j0 < n ? (n - j0 + d_ - 1) / d_ : 0;
        x_.resize(base + n);
        std::copy(hist_.begin(), hist_.end(), x_.begin());
        std::copy(in, in + n, x_.begin() + (std::ptrdiff_t)base);
        out.resize(nout);
        if (nout) fir(reinterpret_cast<const float*>(x_.data() + j0), 2 * d_, h_.data(), (int)(2 * nt_), reinterpret_cast<float*>(out.data()), nout);
        cnt_ = (cnt_ + n) % d_;
        std::copy(x_.end() - (std::ptrdiff_t)base, x_.end(), hist_.begin());
    }
private:
    std::vector<float> h_;
    std::vector<cf32> hist_, x_;
    size_t nt_ = 1, d_ = 1, cnt_ = 0;
};

constexpr int kGroup = 8;   // behind the channel filter the samples are worked on in groups of eight

// What the channel goes through before the equaliser. dc: its slow mean, taken out when dcOut; level: its mean power, over about 500 samples.
// The sums for judging the envelope run on until they are fetched: the power and the magnitude of the samples before the level was brought to 1, and how
// many they were. Groups of zeros (lost samples) are not in them.
struct Level { float dcR = 0, dcI = 0, dcA = 0, level = 0; int age = 0; double power = 0, envelope = 0; uint64_t count = 0; };

// In place, n samples (a whole number of groups): a sample that is not finite becomes 0 (a broken file would otherwise stay for good in the loops behind),
// the mean goes out, and with `scale` the power is brought to 1. lv[g]: the level at group g. watch: keep the sums.
template <class V> DECT2_SIMD_BODY void levelBody(float* re, float* im, size_t n, Level& st, bool dcOut, bool scale, bool watch, float* lv) {
    typedef typename IntOf<V>::T I;
    constexpr int L = sizeof(V) / sizeof(float);
    const I expMask = I{} + 0x7f800000;
    constexpr float kA = 0.0158884f;   // 1 - 0.998^8
    for (size_t g = 0; g < n; g += kGroup) {
        V r[kGroup / L], i[kGroup / L], sr = {}, si = {}, sp = {}, se = {};
        for (int c = 0; c < kGroup / L; c++) {
            r[c] = FMK_LOAD(V, re + g + (size_t)(c * L)); i[c] = FMK_LOAD(V, im + g + (size_t)(c * L));
            const I bad = (I)(((I)r[c] & expMask) == expMask) | (I)(((I)i[c] & expMask) == expMask);
            r[c] = (V)((I)r[c] & ~bad); i[c] = (V)((I)i[c] & ~bad);
            sr += r[c]; si += i[c];
            sp += r[c] * r[c] + i[c] * i[c];
        }
        Vec4f f, h;
        FMK_FOLD(f, sp);
        const bool live = f[0] + f[1] + f[2] + f[3] > 0;
        FMK_FOLD(f, sr); FMK_FOLD(h, si);
        st.dcR += (((f[0] + f[1]) + (f[2] + f[3])) - kGroup * st.dcR) * st.dcA;
        st.dcI += (((h[0] + h[1]) + (h[2] + h[3])) - kGroup * st.dcI) * st.dcA;
        if (dcOut) {
            sp = V{};
            for (int c = 0; c < kGroup / L; c++) { r[c] -= st.dcR; i[c] -= st.dcI; sp += r[c] * r[c] + i[c] * i[c]; }
        }
        FMK_FOLD(f, sp);
        const float sum = (f[0] + f[1]) + (f[2] + f[3]), p = sum * (1.f / kGroup);
        if (watch && live) {
            for (int c = 0; c < kGroup / L; c++) { const V q = r[c] * r[c] + i[c] * i[c]; V m; FMK_ROOT(m, q); se += m; }
            FMK_FOLD(h, se);
            st.power += sum; st.envelope += (h[0] + h[1]) + (h[2] + h[3]); st.count += kGroup;
        }
        // a new level is the plain mean at first: the first sample of all, out of a filter still filling up, says nothing about it
        st.age = st.level > 0 ? std::min(st.age + 1, 64) : 1;
        st.level = st.level > 0 ? st.level + (p - st.level) * std::max(kA, 1.f / (float)st.age) : p;
        lv[g / kGroup] = st.level;
        const float k = scale && st.level > 1e-20f ? 1.f / std::sqrt(st.level) : 1.f;
        for (int c = 0; c < kGroup / L; c++) { FMK_STORE(re + g + (size_t)(c * L), r[c] * k); FMK_STORE(im + g + (size_t)(c * L), i[c] * k); }
    }
}
FMK_DISPATCH(void, level, (float* re, float* im, size_t n, Level& st, bool dcOut, bool scale, bool watch, float* lv), (re, im, n, st, dcOut, scale, watch, lv))

constexpr int kCmaTaps = 16;
// The equaliser's taps, the one for the oldest sample first
struct Cma {
    float wr[kCmaTaps], wi[kCmaTaps];
    int64_t young = 0;                  // for how many more groups the taps take four times the step: they start from nothing
    unsigned turn = 0;                  // which group it is while only one in some is worked on
    double power = 0, envelope = 0;     // sums over the output, and over how many samples
    uint64_t count = 0;
    void reset(int mainTap) {
        for (int k = 0; k < kCmaTaps; k++) wr[k] = wi[k] = 0;
        wr[kCmaTaps - 1 - mainTap] = 1;
    }
};

// The constant modulus equaliser over n samples (a whole number of groups), whose kCmaTaps - 1 predecessors are in front of xr and xi. The taps rest
// within a group and then take the steps of its eight samples together. every: one group in that many (a power of 2) is worked on, with up to four times
// the step, which keeps the taps ready while nothing uses the output; that of the other groups is not written.
template <class V> DECT2_SIMD_BODY void cmaBody(const float* xr, const float* xi, size_t n, Cma& st, int mainTap, unsigned every, float* yr, float* yi) {
    constexpr int L = sizeof(V) / sizeof(float), N = kCmaTaps / L;
    typedef typename IntOf<V>::T I;
    V wr[N], wi[N];
    std::memcpy(wr, st.wr, sizeof st.wr); std::memcpy(wi, st.wi, sizeof st.wi);
    for (size_t g = 0; g < n; g += kGroup) {
        if (every > 1) { st.turn = (st.turn + 1) & (every - 1); if (st.turn) continue; }
        const float mu = st.young > 0 ? 8e-4f : 2e-4f * (float)std::min(every, 4u);
        st.young -= st.young > 0;
        float fr[kCmaTaps], fi[kCmaTaps], er[kGroup], ei[kGroup];
        std::memcpy(fr, wr, sizeof fr); std::memcpy(fi, wi, sizeof fi);
        const float *pr = xr + g - (kCmaTaps - 1), *pi = xi + g - (kCmaTaps - 1);
        I wild = {};
        V sumP = {}, sumE = {};
        for (int c = 0; c < kGroup; c += L) {
            V s[8] = {};   // the four products of a complex one, for the even and for the odd taps: short chains of dependent sums
            for (int k = 0; k < kCmaTaps; k += 2) {
                const V u = FMK_LOAD(V, pr + c + k), v = FMK_LOAD(V, pi + c + k), t = FMK_LOAD(V, pr + c + k + 1), w = FMK_LOAD(V, pi + c + k + 1);
                s[0] += u * fr[k]; s[1] += v * fi[k]; s[2] += u * fi[k]; s[3] += v * fr[k];
                s[4] += t * fr[k + 1]; s[5] += w * fi[k + 1]; s[6] += t * fi[k + 1]; s[7] += w * fr[k + 1];
            }
            const V a = (s[0] + s[4]) - (s[1] + s[5]), b = (s[2] + s[6]) + (s[3] + s[7]);
            FMK_STORE(yr + g + (size_t)c, a); FMK_STORE(yi + g + (size_t)c, b);
            const V p = a * a + b * b, most = V{} + 4.f, e = ((p < most ? p : most) - 1.f) * mu;   // no more than that: eight steps go together
            wild |= ~(I)(p < V{} + 16.f);
            V m; FMK_ROOT(m, p);
            sumP += p; sumE += m;
            FMK_STORE(er + c, a * e); FMK_STORE(ei + c, b * e);
        }
        int bad = 0;
        for (int l = 0; l < L; l++) bad |= wild[l];
        if (bad) {   // diverged: start again
            st.reset(mainTap);
            std::memcpy(wr, st.wr, sizeof st.wr); std::memcpy(wi, st.wi, sizeof st.wi);
            continue;
        }
        Vec4f f, h;
        FMK_FOLD(f, sumP); FMK_FOLD(h, sumE);
        st.power += (f[0] + f[1]) + (f[2] + f[3]); st.envelope += (h[0] + h[1]) + (h[2] + h[3]); st.count += kGroup;
        for (int c = 0; c < N; c++) {   // w[k] -= e[i] conj(x[i - k])
            V a = {}, b = {}, d = {}, q = {};
            for (int i = 0; i < kGroup; i++) {
                const V u = FMK_LOAD(V, pr + i + c * L), v = FMK_LOAD(V, pi + i + c * L);
                a += u * er[i]; d += v * ei[i];
                b += u * ei[i]; q += v * er[i];
            }
            wr[c] -= a + d; wi[c] -= b - q;
        }
    }
    std::memcpy(st.wr, wr, sizeof st.wr); std::memcpy(st.wi, wi, sizeof st.wi);
}
FMK_DISPATCH(void, cma, (const float* xr, const float* xi, size_t n, Cma& st, int mainTap, unsigned every, float* yr, float* yi), (xr, xi, n, st, mainTap, every, yr, yi))

// The discriminator: o[i] = k times the angle of x[i] conj(x[i-1]) for i < n (a whole number of groups), good to about 1e-7 rad (the polynomial of
// Abramowitz & Stegun 4.4.49 on [0, 1]); the angle of nothing is 0.
// p[i] = |x[i]|^2
template <class V> DECT2_SIMD_BODY void discriminateBody(const float* re, const float* im, size_t n, float k, float* o, float* p) {
    typedef typename IntOf<V>::T I;
    constexpr int L = sizeof(V) / sizeof(float);
    const I absMask = I{} + 0x7fffffff, signMask = I{} + INT32_MIN;
    const V zero = {}, halfPi = zero + 1.57079632679f, whole = zero + 3.14159265359f, least = zero + 1e-37f;
    for (size_t i = 0; i < n; i += L) {
        const V ar = FMK_LOAD(V, re + i - 1), ai = FMK_LOAD(V, im + i - 1), br = FMK_LOAD(V, re + i), bi = FMK_LOAD(V, im + i);
        FMK_STORE(p + i, br * br + bi * bi);
        const V yy = bi * ar - br * ai, xx = br * ar + bi * ai;
        const V ax = FMK_ABS(xx), ay = FMK_ABS(yy);
        const I steep = (I)(ay > ax);
        const V hi = (V)(((I)ay & steep) | ((I)ax & ~steep)), lo = (V)(((I)ax & steep) | ((I)ay & ~steep));
        const V a = lo / (hi + least), s = a * a;
        V r = a * (1.f + s * (-0.3333314528f + s * (0.1999355085f + s * (-0.1420889944f + s * (0.1065626393f + s * (-0.0752896400f + s * (0.0429096138f + s * (-0.0161657367f + s * 0.0028662257f))))))));
        r = (V)(((I)(halfPi - r) & steep) | ((I)r & ~steep));
        const I left = (I)(xx < zero);
        r = (V)(((I)(whole - r) & left) | ((I)r & ~left));
        FMK_STORE(o + i, (V)((I)r ^ ((I)(yy < zero) & signMask)) * k);
    }
}
FMK_DISPATCH(void, discriminate, (const float* re, const float* im, size_t n, float k, float* o, float* p), (re, im, n, k, o, p))

// The running mean of eight values of f (seven older ones in front), as a bin: b[i] = mean k + o rounded down, or a number below 0
template <class V> DECT2_SIMD_BODY void binsBody(const float* f, size_t n, float k, float o, int32_t* b) {
    typedef typename IntOf<V>::T I;
    constexpr int L = sizeof(V) / sizeof(float);
    for (size_t i = 0; i < n; i += L) {
        V s = {};
        for (int j = 0; j < 8; j++) s += FMK_LOAD(V, f + i - j);
        const V v = s * (0.125f * k) + o;
        const I w = __builtin_convertvector(v, I) | (I)(v < V{});   // the conversion rounds towards 0: below 0 it is -1
        FMK_STORE(b + i, w);
    }
}
FMK_DISPATCH(void, bins, (const float* f, size_t n, float k, float o, int32_t* b), (f, n, k, o, b))

// how many of n samples (a whole number of groups) have |f| above `most` while their power p is below `part` of the level
template <class V> DECT2_SIMD_BODY uint64_t clicksBody(const float* f, const float* p, const float* lv, size_t n, float most, float part) {
    typedef typename IntOf<V>::T I;
    constexpr int L = sizeof(V) / sizeof(float);
    const I absMask = I{} + 0x7fffffff;
    I c = {};
    for (size_t g = 0; g < n; g += kGroup) {
        const V t = V{} + part * lv[g / kGroup], m = V{} + most;
        for (int i = 0; i < kGroup; i += L) c -= (I)(FMK_LOAD(V, p + g + (size_t)i) < t) & (I)(FMK_ABS(FMK_LOAD(V, f + g + (size_t)i)) > m);
    }
    uint64_t s = 0;
    for (int l = 0; l < L; l++) s += (uint64_t)(uint32_t)c[l];
    return s;
}
FMK_DISPATCH(uint64_t, clicks, (const float* f, const float* p, const float* lv, size_t n, float most, float part), (f, p, lv, n, most, part))

} // namespace fmk
} // namespace dect2
