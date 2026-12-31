// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mixed-radix FFT (see dtmb_fft.h). Decimation in time in Stockham form: a level of radix r with sub-length m (n = r m) and stride s reads
// in[q + s (r p + k)] for k < r, multiplies by exp(-j 2 pi p k / n), takes the r point DFT and writes out[q + s (p + m j)]. The levels are
// applied from the one with the largest stride (the first radix to be computed) to the one with stride 1, which produces the natural order.
#include "dect2/dtmb/dtmb_fft.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#endif

namespace dect2::dtmb {

namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559;

// Eight values of q per pass in the AVX2 copy, else four (eight of them are slow outside AVX2 with g++). Loaded and stored by copy: g++ forgets an
// aligned(4) on a type that is a template argument, and its aligned instructions then crash on ordinary memory
typedef float Vec4 __attribute__((vector_size(16)));
typedef float Vec8 __attribute__((vector_size(32)));
template <class V> DECT2_SIMD_BODY void loadVec(V& v, const float* p) { std::memcpy(&v, p, sizeof v); }
template <class V> DECT2_SIMD_BODY void storeVec(float* p, const V& v) { std::memcpy(p, &v, sizeof v); }

// r point DFT on split values (forward sign), values held in small arrays so that the compiler keeps them in registers; V: float or a vector
template <int R>
struct Dft;

template <>
struct Dft<2> {
    template <class V>
    DECT2_SIMD_BODY void run(const V* xr, const V* xi, V* yr, V* yi) {
        yr[0] = xr[0] + xr[1]; yi[0] = xi[0] + xi[1];
        yr[1] = xr[0] - xr[1]; yi[1] = xi[0] - xi[1];
    }
};

template <>
struct Dft<4> {
    template <class V>
    DECT2_SIMD_BODY void run(const V* xr, const V* xi, V* yr, V* yi) {
        const V s0r = xr[0] + xr[2], s0i = xi[0] + xi[2], s1r = xr[0] - xr[2], s1i = xi[0] - xi[2];
        const V s2r = xr[1] + xr[3], s2i = xi[1] + xi[3], dr = xr[1] - xr[3], di = xi[1] - xi[3];
        yr[0] = s0r + s2r; yi[0] = s0i + s2i;
        yr[2] = s0r - s2r; yi[2] = s0i - s2i;
        yr[1] = s1r + di; yi[1] = s1i - dr;   // s1 - j d
        yr[3] = s1r - di; yi[3] = s1i + dr;   // s1 + j d
    }
};

template <int R>
struct OddCoef {
    float c[R / 2 + 1][R / 2 + 1], s[R / 2 + 1][R / 2 + 1];
    OddCoef() {
        for (int m = 1; m <= R / 2; m++) for (int k = 1; k <= R / 2; k++) {
            const double a = kTwoPi * k * m / R;
            c[m][k] = (float)std::cos(a); s[m][k] = (float)std::sin(a);
        }
    }
};

template <int R>
inline const OddCoef<R>& coef() { static const OddCoef<R> c; return c; }

// odd radix (3, 5, 7): out[m] = x0 + sum_k (x_k + x_{R-k}) cos(2 pi k m / R) - j sum_k (x_k - x_{R-k}) sin(2 pi k m / R)
template <int R>
struct DftOdd {
    template <class V>
    DECT2_SIMD_BODY void run(const V* xr, const V* xi, V* yr, V* yi, const OddCoef<R>& t) {
        constexpr int H = R / 2;
        V sr[H + 1], si[H + 1], dr[H + 1], di[H + 1];
        V tr = xr[0], ti = xi[0];
        for (int k = 1; k <= H; k++) {
            sr[k] = xr[k] + xr[R - k]; si[k] = xi[k] + xi[R - k];
            dr[k] = xr[k] - xr[R - k]; di[k] = xi[k] - xi[R - k];
            tr += sr[k]; ti += si[k];
        }
        yr[0] = tr; yi[0] = ti;
        for (int m = 1; m <= H; m++) {
            V ar = xr[0] + t.c[m][1] * sr[1], ai = xi[0] + t.c[m][1] * si[1], br = t.s[m][1] * dr[1], bi = t.s[m][1] * di[1];
            for (int k = 2; k <= H; k++) {
                ar += t.c[m][k] * sr[k]; ai += t.c[m][k] * si[k];
                br += t.s[m][k] * dr[k]; bi += t.s[m][k] * di[k];
            }
            yr[m] = ar + bi; yi[m] = ai - br;
            yr[R - m] = ar - bi; yi[R - m] = ai + br;
        }
    }
};

template <int R, class V>
DECT2_SIMD_BODY void butterfly(const V* xr, const V* xi, V* yr, V* yi) {
    if constexpr (R == 2) Dft<2>::run(xr, xi, yr, yi);
    else if constexpr (R == 4) Dft<4>::run(xr, xi, yr, yi);
    else DftOdd<R>::run(xr, xi, yr, yi, coef<R>());
}

// The sub-transforms q .. q + (values in V) - 1 of one p. ir .. oi: the R rows of the input and of the output. Turn: false when all twiddles are 1
template <int R, class V, bool Turn>
DECT2_SIMD_BODY void columns(const float* const* ir, const float* const* ii, float* const* orr, float* const* oi, const float* wr, const float* wi, int q) {
    V xr[R], xi[R], yr[R], yi[R];
    loadVec(xr[0], ir[0] + q); loadVec(xi[0], ii[0] + q);
    for (int k = 1; k < R; k++) {
        V a, b;
        loadVec(a, ir[k] + q); loadVec(b, ii[k] + q);
        if constexpr (!Turn) { xr[k] = a; xi[k] = b; continue; }
        xr[k] = a * wr[k] - b * wi[k];
        xi[k] = a * wi[k] + b * wr[k];
    }
    butterfly<R, V>(xr, xi, yr, yi);
    for (int k = 0; k < R; k++) { storeVec(orr[k] + q, yr[k]); storeVec(oi[k] + q, yi[k]); }
}

// One level: p < m, q < s. W: the widest vector
template <int R, class W, bool Turn>
DECT2_SIMD_BODY void level(const float* inr, const float* ini, float* outr, float* outi, int m, int s, const float* twr, const float* twi) {
    constexpr int lanes = (int)(sizeof(W) / sizeof(float));
    for (int p = 0; p < m; p++) {
        float wr[R], wi[R];
        wr[0] = 1.f; wi[0] = 0.f;
        for (int k = 1; k < R; k++) { wr[k] = twr[(k - 1) * m + p]; wi[k] = twi[(k - 1) * m + p]; }
        const float* ir[R];
        const float* ii[R];
        float* orr[R];
        float* oi[R];
        for (int k = 0; k < R; k++) {
            ir[k] = inr + (size_t)s * (size_t)(R * p + k); ii[k] = ini + (size_t)s * (size_t)(R * p + k);
            orr[k] = outr + (size_t)s * (size_t)(p + m * k); oi[k] = outi + (size_t)s * (size_t)(p + m * k);
        }
        int q = 0;
        if (lanes > 4) for (; q + lanes <= s; q += lanes) columns<R, W, Turn>(ir, ii, orr, oi, wr, wi, q);
        for (; q + 4 <= s; q += 4) columns<R, Vec4, Turn>(ir, ii, orr, oi, wr, wi, q);
        for (; q < s; q++) columns<R, float, Turn>(ir, ii, orr, oi, wr, wi, q);
    }
}

template <class W, bool Turn>
DECT2_SIMD_BODY void applyLevel(int r, const float* inr, const float* ini, float* outr, float* outi, int m, int s, const float* twr, const float* twi) {
    switch (r) {
    case 2: level<2, W, Turn>(inr, ini, outr, outi, m, s, twr, twi); break;
    case 3: level<3, W, Turn>(inr, ini, outr, outi, m, s, twr, twi); break;
    case 4: level<4, W, Turn>(inr, ini, outr, outi, m, s, twr, twi); break;
    case 5: level<5, W, Turn>(inr, ini, outr, outi, m, s, twr, twi); break;
    default: level<7, W, Turn>(inr, ini, outr, outi, m, s, twr, twi); break;
    }
}

// The last level on x86-64, with a compiler that has the shuffle built-in (Clang, GCC 12 and newer); the ARM build has hand-written NEON
#if !defined(DECT2_NO_SIMD) && defined(__x86_64__) && defined(__has_builtin)
#if __has_builtin(__builtin_shufflevector)
#define DTMB_X86_VEC 1
#endif
#endif
} // namespace

MixedFft::MixedFft(int n) : n_(n) {
    if (n < 1) throw std::invalid_argument("MixedFft: size");
    // radices from the top level (stride 1) down: a 4 first so that the last pass is the cheapest and runs over p, then the rest
    std::vector<int> top;
    int rest = n;
    while (rest % 4 == 0) { top.push_back(4); rest /= 4; }   // (4096 = six radix 4 passes; one radix 4 and ten radix 2 passes took twice as long)
    while (rest % 2 == 0) { top.push_back(2); rest /= 2; }
    while (rest % 3 == 0) { top.push_back(3); rest /= 3; }
    while (rest % 5 == 0) { top.push_back(5); rest /= 5; }
    while (rest % 7 == 0) { top.push_back(7); rest /= 7; }
    if (rest != 1) throw std::invalid_argument("MixedFft: prime factors other than 2, 3, 5, 7");
    int len = n, s = 1;
    std::vector<Level> fromTop;
    for (int r : top) {
        Level L;
        L.r = r; L.n = len; L.m = len / r; L.s = s;
        L.twr.resize((size_t)(r - 1) * (size_t)L.m); L.twi.resize(L.twr.size());
        for (int k = 1; k < r; k++) for (int p = 0; p < L.m; p++) {
            const double a = -kTwoPi * (double)p * (double)k / (double)len;
            L.twr[(size_t)((k - 1) * L.m + p)] = (float)std::cos(a);
            L.twi[(size_t)((k - 1) * L.m + p)] = (float)std::sin(a);
        }
        fromTop.push_back(std::move(L));
        s *= r; len /= r;
    }
    levels_.assign(fromTop.rbegin(), fromTop.rend());   // the deepest level is computed first
    ar_.resize((size_t)n); ai_.resize((size_t)n); br_.resize((size_t)n); bi_.resize((size_t)n);
}

namespace {
// The last level (radix 4, stride 1) writes interleaved complex values straight into x. sg = -1 conjugates (inverse transform).
DECT2_SIMD_BODY void lastLevel4(const float* inr, const float* ini, cf32* x, int m, const float* twr, const float* twi, float sg) {
    float* xf = reinterpret_cast<float*>(x);
    int p = 0;
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
    const float32x4_t sgv = vdupq_n_f32(sg);
    for (; p + 4 <= m; p += 4) {
        const float32x4x4_t a = vld4q_f32(inr + 4 * p), b = vld4q_f32(ini + 4 * p);
        float32x4_t xr[4], xi[4];
        xr[0] = a.val[0]; xi[0] = b.val[0];
        for (int k = 1; k < 4; k++) {
            const float32x4_t wr = vld1q_f32(twr + (k - 1) * m + p), wi = vld1q_f32(twi + (k - 1) * m + p);
            xr[k] = vsubq_f32(vmulq_f32(a.val[k], wr), vmulq_f32(b.val[k], wi));
            xi[k] = vaddq_f32(vmulq_f32(a.val[k], wi), vmulq_f32(b.val[k], wr));
        }
        const float32x4_t s0r = vaddq_f32(xr[0], xr[2]), s0i = vaddq_f32(xi[0], xi[2]), s1r = vsubq_f32(xr[0], xr[2]), s1i = vsubq_f32(xi[0], xi[2]);
        const float32x4_t s2r = vaddq_f32(xr[1], xr[3]), s2i = vaddq_f32(xi[1], xi[3]), dr = vsubq_f32(xr[1], xr[3]), di = vsubq_f32(xi[1], xi[3]);
        float32x4_t yr[4], yi[4];
        yr[0] = vaddq_f32(s0r, s2r); yi[0] = vaddq_f32(s0i, s2i);
        yr[2] = vsubq_f32(s0r, s2r); yi[2] = vsubq_f32(s0i, s2i);
        yr[1] = vaddq_f32(s1r, di); yi[1] = vsubq_f32(s1i, dr);
        yr[3] = vsubq_f32(s1r, di); yi[3] = vaddq_f32(s1i, dr);
        for (int j = 0; j < 4; j++) {
            float32x4x2_t o; o.val[0] = yr[j]; o.val[1] = vmulq_f32(yi[j], sgv);
            vst2q_f32(xf + 2 * (p + m * j), o);
        }
    }
#endif
#if defined(DTMB_X86_VEC)
    // x86: the same four lanes per pass as the NEON code above, with the 4x4 transpose done by shuffles.
    // The twiddles depend on p only, and the table is contiguous in p, so they load as one vector per k.
    {
        typedef float v4sf __attribute__((vector_size(16), aligned(4)));
        const v4sf sgv = (v4sf){sg, sg, sg, sg};
        for (; p + 4 <= m; p += 4) {
            const v4sf r0 = *(const v4sf*)(inr + 4 * (size_t)p), r1 = *(const v4sf*)(inr + 4 * (size_t)p + 4), r2 = *(const v4sf*)(inr + 4 * (size_t)p + 8), r3 = *(const v4sf*)(inr + 4 * (size_t)p + 12);
            const v4sf i0 = *(const v4sf*)(ini + 4 * (size_t)p), i1 = *(const v4sf*)(ini + 4 * (size_t)p + 4), i2 = *(const v4sf*)(ini + 4 * (size_t)p + 8), i3 = *(const v4sf*)(ini + 4 * (size_t)p + 12);
            const v4sf t0 = __builtin_shufflevector(r0, r1, 0, 4, 1, 5), t1 = __builtin_shufflevector(r0, r1, 2, 6, 3, 7);
            const v4sf t2 = __builtin_shufflevector(r2, r3, 0, 4, 1, 5), t3 = __builtin_shufflevector(r2, r3, 2, 6, 3, 7);
            const v4sf ar0 = __builtin_shufflevector(t0, t2, 0, 1, 4, 5), ar1 = __builtin_shufflevector(t0, t2, 2, 3, 6, 7);
            const v4sf ar2 = __builtin_shufflevector(t1, t3, 0, 1, 4, 5), ar3 = __builtin_shufflevector(t1, t3, 2, 3, 6, 7);
            const v4sf u0 = __builtin_shufflevector(i0, i1, 0, 4, 1, 5), u1 = __builtin_shufflevector(i0, i1, 2, 6, 3, 7);
            const v4sf u2 = __builtin_shufflevector(i2, i3, 0, 4, 1, 5), u3 = __builtin_shufflevector(i2, i3, 2, 6, 3, 7);
            const v4sf ai0 = __builtin_shufflevector(u0, u2, 0, 1, 4, 5), ai1 = __builtin_shufflevector(u0, u2, 2, 3, 6, 7);
            const v4sf ai2 = __builtin_shufflevector(u1, u3, 0, 1, 4, 5), ai3 = __builtin_shufflevector(u1, u3, 2, 3, 6, 7);
            v4sf xr[4], xi[4];
            xr[0] = ar0; xi[0] = ai0;   // k = 0: twiddle 1
            for (int k = 1; k < 4; k++) {
                const v4sf wr = *(const v4sf*)(twr + (size_t)(k - 1) * m + p), wi = *(const v4sf*)(twi + (size_t)(k - 1) * m + p);
                const v4sf a = (k == 1 ? ar1 : k == 2 ? ar2 : ar3), b = (k == 1 ? ai1 : k == 2 ? ai2 : ai3);
                xr[k] = a * wr - b * wi;
                xi[k] = a * wi + b * wr;
            }
            const v4sf s0r = xr[0] + xr[2], s0i = xi[0] + xi[2], s1r = xr[0] - xr[2], s1i = xi[0] - xi[2];
            const v4sf s2r = xr[1] + xr[3], s2i = xi[1] + xi[3], dr = xr[1] - xr[3], di = xi[1] - xi[3];
            const v4sf yr[4] = {s0r + s2r, s1r + di, s0r - s2r, s1r - di};
            const v4sf yi[4] = {(s0i + s2i) * sgv, (s1i - dr) * sgv, (s0i - s2i) * sgv, (s1i + dr) * sgv};
            for (int j = 0; j < 4; j++) {   // x[p + m*j]: the four p's, interleaved (re, sg * im)
                float* o = xf + 2 * (size_t)(p + m * j);
                *(v4sf*)(o) = __builtin_shufflevector(yr[j], yi[j], 0, 4, 1, 5);
                *(v4sf*)(o + 4) = __builtin_shufflevector(yr[j], yi[j], 2, 6, 3, 7);
            }
        }
    }
#endif
    for (; p < m; p++) {
        float xr[4], xi[4], yr[4], yi[4];
        xr[0] = inr[4 * p]; xi[0] = ini[4 * p];
        for (int k = 1; k < 4; k++) {
            const float a = inr[4 * p + k], b = ini[4 * p + k], wr = twr[(k - 1) * m + p], wi = twi[(k - 1) * m + p];
            xr[k] = a * wr - b * wi; xi[k] = a * wi + b * wr;
        }
        Dft<4>::run(xr, xi, yr, yi);
        for (int j = 0; j < 4; j++) x[p + m * j] = cf32(yr[j], sg * yi[j]);
    }
}
} // namespace

template <class W>
DECT2_SIMD_MEMBER_BODY void MixedFft::runBody(cf32* x, bool inv, size_t from) {
    const int N = n_;
    // split the input (the inverse transform is the forward one of the conjugate)
    const float sg = inv ? -1.f : 1.f;
    if (from == 0) {
        const float* xf = reinterpret_cast<const float*>(x);
        int i = 0;
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
        const float32x4_t sgv = vdupq_n_f32(sg);
        for (; i + 4 <= N; i += 4) {
            const float32x4x2_t v = vld2q_f32(xf + 2 * i);
            vst1q_f32(&ar_[(size_t)i], v.val[0]);
            vst1q_f32(&ai_[(size_t)i], vmulq_f32(v.val[1], sgv));
        }
#endif
        for (; i < N; i++) { ar_[(size_t)i] = xf[2 * i]; ai_[(size_t)i] = sg * xf[2 * i + 1]; }
    }
    float* ir = ar_.data(); float* ii = ai_.data();
    float* orr = br_.data(); float* oi = bi_.data();
    const size_t last = levels_.size() - 1;
    for (size_t li = from; li < levels_.size(); li++) {
        const Level& L = levels_[li];
        if (li == last && L.r == 4 && L.s == 1) { lastLevel4(ir, ii, x, L.m, L.twr.data(), L.twi.data(), sg); return; }
        if (L.m == 1) applyLevel<W, false>(L.r, ir, ii, orr, oi, 1, L.s, L.twr.data(), L.twi.data());
        else applyLevel<W, true>(L.r, ir, ii, orr, oi, L.m, L.s, L.twr.data(), L.twi.data());
        std::swap(ir, orr); std::swap(ii, oi);
    }
    for (int i = 0; i < N; i++) x[i] = cf32(ir[i], sg * ii[i]);
}

} // namespace dect2::dtmb

namespace dect2::dtmb {
DECT2_AVX2_TARGET void MixedFft::runAvx2(cf32* x, bool inv, size_t from) { runBody<Vec8>(x, inv, from); }
void MixedFft::run(cf32* x, bool inv, size_t from) {
#ifdef DECT2_X86_DISPATCH
    if (cpuHasAvx2()) { runAvx2(x, inv, from); return; }
#endif
    runBody<Vec4>(x, inv, from);
}
void MixedFft::forwardEnds(cf32* x, int head, int tail) {
    const Level& L = levels_.front();
    const int s = L.s, r = L.r;
    if (levels_.size() < 2 || head > s || tail > s) {
        std::fill(x + head, x + (n_ - tail), cf32(0, 0));
        run(x, false);
        return;
    }
    // The first level (all its twiddles are 1) sees at most two values other than zero in a column: the first from the head, the last from the tail
    for (int m = 0; m < r; m++) {
        float* or_ = &ar_[(size_t)(s * m)]; float* oi = &ai_[(size_t)(s * m)];
        for (int q = 0; q < head; q++) { or_[q] = x[q].real(); oi[q] = x[q].imag(); }
        std::fill(or_ + head, or_ + s, 0.f); std::fill(oi + head, oi + s, 0.f);
        const double a = kTwoPi * m / r;
        const float c = (float)std::cos(a), d = (float)std::sin(a);
        for (int q = s - tail; q < s; q++) {
            const float re = x[n_ - s + q].real(), im = x[n_ - s + q].imag();
            or_[q] += re * c - im * d;
            oi[q] += im * c + re * d;
        }
    }
    run(x, false, 1);
}
} // namespace dect2::dtmb
