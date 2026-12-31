// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-C receiver, the sample-rate and symbol-rate parts: see dvbc_dsp.h.
#include "dvbc_dsp.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#if defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#endif

namespace dect2 {
namespace dvbcdsp {

using math::kPi;

// The kernels are written for a vector type V: eight floats in the AVX2 copy, four elsewhere (an eight-float vector goes through memory on a
// processor whose registers hold four). U is the same type in memory, at any address; I the whole numbers of the same width.
struct Four {
    typedef float V __attribute__((vector_size(16)));
    typedef float U __attribute__((vector_size(16), aligned(4), may_alias));
    typedef int32_t I __attribute__((vector_size(16)));
    typedef int32_t J __attribute__((vector_size(16), aligned(4), may_alias));
};
struct Eight {
    typedef float V __attribute__((vector_size(32)));
    typedef float U __attribute__((vector_size(32), aligned(4), may_alias));
    typedef int32_t I __attribute__((vector_size(32)));
    typedef int32_t J __attribute__((vector_size(32), aligned(4), may_alias));
};
#define DVBC_LOAD(p) (*(const typename K::U*)(p))
#define DVBC_STORE(p, v) (*(typename K::U*)(p) = (v))
#if defined(DECT2_X86_DISPATCH)
#define DVBC_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET static ret name##Avx2 params { return name##Body<Eight> args; } \
    static ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Four> args; }
#else
#define DVBC_DISPATCH(ret, name, params, args) \
    static ret name params { return name##Body<Four> args; }
#endif

const Grid& grid(int qam) {
    static const std::vector<Grid> all = [] {
        std::vector<Grid> v((size_t)dvbc::kNumQam);
        for (int q = 0; q < dvbc::kNumQam; q++) {
            const dvbc::Constellation& c = dvbc::constellation(q);
            Grid& g = v[(size_t)q];
            g.k = 1.f / (2 * c.unit); g.unit = c.unit; g.cells = c.cells; g.bits = c.bits; g.square = c.cells * c.cells == c.order;
            for (int i = 0; i < c.cells * c.cells; i++) {
                const int s = c.lut[(size_t)i];
                const cf32 d = c.pts[(size_t)s];
                const float n = std::norm(d) + 1e-9f;
                g.dr[i] = d.real(); g.di[i] = d.imag(); g.pr[i] = d.real() / n; g.pi[i] = d.imag() / n;
                g.sym[i] = (uint8_t)s;
                g.symConj[i] = (uint8_t)c.lut[(size_t)((c.cells - 1 - i / c.cells) * c.cells + i % c.cells)];
            }
            for (int s = 0; s < c.order; s++) { g.quad[s] = (uint8_t)dvbc::quadOf(s >> (c.bits - 2)); g.low[s] = (uint8_t)(s & ((1 << (c.bits - 2)) - 1)); }
        }
        return v;
    }();
    return all[(size_t)std::clamp(qam, 0, dvbc::kNumQam - 1)];
}

// ---------------------------------------------------------------- mixer

// up to 256 samples; (cr, ci): the oscillator at the first one, (tr, ti): the oscillator from sample to sample
template <class K> DECT2_SIMD_BODY void mixBody(const cf32* x, float* yr, float* yi, int n, double* dc, double dcRate, float cr, float ci, const float* tr, const float* ti) {
    using V = typename K::V;
    constexpr int W = sizeof(V) / sizeof(float);
    for (int i = 0; i < n; i += 16) {
        const int m = std::min(16, n - i);
        float a[16] = {}, b[16] = {};
        const float* p = reinterpret_cast<const float*>(x + i);
        if (m == 16) for (int k = 0; k < 16; k++) { a[k] = p[2 * k]; b[k] = p[2 * k + 1]; }
        else for (int k = 0; k < m; k++) { a[k] = p[2 * k]; b[k] = p[2 * k + 1]; }
        V sa = {}, sb = {};
        for (int k = 0; k < 16; k += W) { sa += DVBC_LOAD(a + k); sb += DVBC_LOAD(b + k); }
        float ra = 0, rb = 0;
        for (int k = 0; k < W; k++) { ra += sa[k]; rb += sb[k]; }
        dc[0] += dcRate * (ra - m * dc[0]); dc[1] += dcRate * (rb - m * dc[1]);
        const float d0 = (float)dc[0], d1 = (float)dc[1];
        float oa[16], ob[16];
        float* qa = m == 16 ? yr + i : oa; float* qb = m == 16 ? yi + i : ob;
        for (int k = 0; k < 16; k += W) {
            const V u = DVBC_LOAD(a + k) - d0, v = DVBC_LOAD(b + k) - d1, c = DVBC_LOAD(tr + i + k), d = DVBC_LOAD(ti + i + k);
            const V wr = c * cr - d * ci, wi = c * ci + d * cr;
            DVBC_STORE(qa + k, u * wr - v * wi); DVBC_STORE(qb + k, u * wi + v * wr);
        }
        if (m < 16) for (int k = 0; k < m; k++) { yr[i + k] = oa[k]; yi[i + k] = ob[k]; }
    }
}
DVBC_DISPATCH(void, mix, (const cf32* x, float* yr, float* yi, int n, double* dc, double dcRate, float cr, float ci, const float* tr, const float* ti), (x, yr, yi, n, dc, dcRate, cr, ci, tr, ti))

void Mixer::run(const cf32* x, float* yr, float* yi, size_t n, double step, double dcRate) {
    float tr[256], ti[256];
    for (int k = 0; k < 256; k++) { tr[k] = (float)std::cos(step * k); ti[k] = (float)std::sin(step * k); }
    double dc[2] = {dcR, dcI};
    for (size_t i = 0; i < n; i += 256) {
        const int m = (int)std::min<size_t>(256, n - i);
        mix(x + i, yr + i, yi + i, m, dc, dcRate, (float)std::cos(ph), (float)std::sin(ph), tr, ti);
        ph = std::remainder(ph + step * m, 2 * kPi);
    }
    dcR = dc[0]; dcI = dc[1];
}

// ---------------------------------------------------------------- loops

void Loop::setFilter(double samplesPerSymbol, double rollOff) {
    sps = samplesPerSymbol;
    K = (int)std::ceil(8 * sps);
    stride = (2 * K + 7) / 8 * 8;
    taps.assign((size_t)kPhases * (size_t)stride, 0);
    for (int p = 0; p < kPhases; p++)
        for (int j = 0; j < 2 * K; j++) taps[(size_t)p * (size_t)stride + (size_t)j] = (float)dvbc::rrc(((double)p / kPhases + K - 1 - j) / sps, rollOff);
}

// sine and cosine of an angle of a few radians, to the precision of a float
static __attribute__((noinline)) void sinCos(double a, float& s, float& c) {
    const double t = a * (2 / kPi);
    const int q = std::fabs(t) < 1e9 ? (int)(t + (t >= 0 ? 0.5 : -0.5)) : 0;
    const float r = (float)(a - q * (kPi / 2)), z = r * r;
    const float si = ((-1.9515295891e-4f * z + 8.3321608736e-3f) * z - 1.6666654611e-1f) * z * r + r;
    const float co = ((2.443315711809948e-5f * z - 1.388731625493765e-3f) * z + 4.166664568298827e-2f) * z * z - 0.5f * z + 1.f;
    s = q & 1 ? co : si; c = q & 1 ? si : co;
    if (q & 2) s = -s;
    if ((q + 1) & 2) c = -c;
}

// the gain from its definition: while the average builds up, and after a burst. Not inlined: the compiler would divide in every round
static __attribute__((noinline)) double gainOf(double power) { return 1.0 / std::sqrt(power + 1e-20); }
static __attribute__((noinline)) double firstMean(double mean, double x, uint64_t n) { return mean + (x - mean) / (double)n; }

// the sums of the lanes of four vectors
static inline __attribute__((always_inline)) Four::V sums(Four::V a, Four::V b, Four::V c, Four::V d) {
    const Four::V p = {a[0], b[0], c[0], d[0]}, q = {a[1], b[1], c[1], d[1]}, r = {a[2], b[2], c[2], d[2]}, t = {a[3], b[3], c[3], d[3]};
    return (p + q) + (r + t);
}
#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET static inline Four::V sums(const Eight::V& a, const Eight::V& b, const Eight::V& c, const Eight::V& d) {
    const __m256 p = _mm256_hadd_ps(_mm256_hadd_ps((__m256)a, (__m256)b), _mm256_hadd_ps((__m256)c, (__m256)d));
    return (Four::V)_mm_add_ps(_mm256_castps256_ps128(p), _mm256_extractf128_ps(p, 1));
}
#endif

template <class K> DECT2_SIMD_BODY int loopBody(Loop& s, Adapt how, const Grid* g, float mu, const float* xr, const float* xi, size_t n, int maxSyms, float* outR, float* outI) {
    using V = typename K::V;
    constexpr int W = sizeof(V) / sizeof(float);
    const int stride = s.stride, half = s.K, nTaps = s.nTaps;
    const float* const taps = s.taps.data();
    // the time as a whole number in 2^-32 samples: sample and filter phase are then bit fields, and the way from one symbol's timing error to the
    // next filter, which sets the pace of this loop, is short
    constexpr double kOne = 4294967296.0;
    const int64_t end = (int64_t)(((double)n - half - 1 - 0.51 * s.sps) * kOne);   // the symbol comes half a symbol after tau
    const double step = s.sps / 2 * kOne, pull = 0.01 * step;
    int64_t tau = (int64_t)(s.tau * kOne);
    double tnu = s.tnu, agcP = s.agcP, gain = s.gain, theta = s.theta, nu = s.nu;
    float prevR = s.prevR, prevI = s.prevI;
    int upos = s.upos, tick = s.tick, syms = 0;
    bool ok = true;
    float* const wr = s.wr; float* const wi = s.wi;
    float sn, cs;   // of theta: turned on by every symbol's small step, and taken from the angle at the start of each run
    sinCos(theta, sn, cs);
    while (syms < maxSyms && tau < end) {
        // the matched filter in the middle between two symbols (0) and at the symbol (1)
        const double adv = step * (1 + tnu);
        const int64_t tau1 = tau + (int64_t)adv;
        const float* h0 = taps + (size_t)(tau >> 24 & (kPhases - 1)) * (size_t)stride;
        const float* h1 = taps + (size_t)(tau1 >> 24 & (kPhases - 1)) * (size_t)stride;
        const int64_t at0 = (tau >> 32) - half + 1, at1 = (tau1 >> 32) - half + 1;
        const float* a0 = xr + at0; const float* b0 = xi + at0;
        const float* a1 = xr + at1; const float* b1 = xi + at1;
        V r0 = {}, r1 = {}, i0 = {}, i1 = {};
        for (int j = 0; j < stride; j += W) {
            const V c = DVBC_LOAD(h0 + j), d = DVBC_LOAD(h1 + j);
            r0 += c * DVBC_LOAD(a0 + j); i0 += c * DVBC_LOAD(b0 + j);
            r1 += d * DVBC_LOAD(a1 + j); i1 += d * DVBC_LOAD(b1 + j);
        }
        Four::V y = sums(r0, r1, i0, i1);   // re 0, re 1, im 0, im 1
        const Four::V y2 = y * y;
        const double pw = (double)((y2[0] + y2[1]) + (y2[2] + y2[3]));   // of the two together
        if (__builtin_expect(s.agcN < 1000, 0)) { s.agcN += 2; agcP = firstMean(agcP, 0.5 * pw, s.agcN / 2); gain = gainOf(agcP); y *= (float)gain; }
        else {   // (the gain of the symbol before: it moves by some 1e-5 at a time)
            y *= (float)gain;
            agcP += 2e-5 * (pw - 2 * agcP);
            const double t = agcP * gain * gain;   // 1 / sqrt(agcP) follows by one Newton step, unless a burst moved it far
            if (__builtin_expect(t > 0.999 && t < 1.001, 1)) gain *= 1.5 - 0.5 * t; else gain = gainOf(agcP);
        }
        std::memcpy(s.ur + upos, &y, 8); std::memcpy(s.ur + upos + nTaps, &y, 8);
        std::memcpy(s.ui + upos, reinterpret_cast<const char*>(&y) + 8, 8); std::memcpy(s.ui + upos + nTaps, reinterpret_cast<const char*>(&y) + 8, 8);
        upos += 2; if (upos == nTaps) upos = 0;
        const float yr = y[1], yi = y[3];
        const float e = (yr - prevR) * y[0] + (yi - prevI) * y[2];
        if (__builtin_expect(!std::isfinite(e) || !std::isfinite(agcP), 0)) { ok = false; break; }
        prevR = yr; prevI = yi;
        const double by = std::clamp(e, -50.f, 50.f);   // a signal stays far below; an impulse must not throw the time out of the buffer
        tnu = std::clamp(tnu - 3e-7 * by, -3e-3, 3e-3);
        tau = tau1 + (int64_t)(adv - pull * by);
        // the equaliser
        const float* ur = s.ur + upos; const float* ui = s.ui + upos;
        V zr = {}, zi = {};
        int j = 0;
        for (; j + W <= nTaps; j += W) {
            const V c = DVBC_LOAD(wr + j), d = DVBC_LOAD(wi + j), u = DVBC_LOAD(ur + j), v = DVBC_LOAD(ui + j);
            zr += c * u; zr -= d * v; zi += c * v; zi += d * u;
        }
        float qr = 0, qi = 0;
        for (int l = 0; l < W; l += 4) { qr += (zr[l] + zr[l + 1]) + (zr[l + 2] + zr[l + 3]); qi += (zi[l] + zi[l + 1]) + (zi[l + 2] + zi[l + 3]); }
        if (W == 8 && j < nTaps) {   // the last four of 28
            typedef Four::V F; typedef Four::U G;
            const F c = *(const G*)(wr + j), d = *(const G*)(wi + j), u = *(const G*)(ur + j), v = *(const G*)(ui + j);
            const F x = c * u - d * v, y = c * v + d * u;
            qr += (x[0] + x[1]) + (x[2] + x[3]); qi += (y[0] + y[1]) + (y[2] + y[3]);
        }
        // the error, and the step of the taps
        float sr = 0, si = 0;
        bool update = false;
        if (how == Adapt::Blind) {
            const float m = mu * (qr * qr + qi * qi - 1.36f);
            sr = m * qr; si = m * qi; update = true;
        } else if (how != Adapt::Hold) {
            const float tr = qr * cs + qi * sn, ti = qi * cs - qr * sn;
            const float top = (float)g->cells - 0.001f, mid = (float)(g->cells / 2);
            float fx = tr * g->k + mid, fy = ti * g->k + mid;
            fx = fx > 0 ? fx : 0; fx = fx < top ? fx : top;   // (also a not-a-number gives a cell of the grid)
            fy = fy > 0 ? fy : 0; fy = fy < top ? fy : top;
            const int cell = (int)fy * g->cells + (int)fx;
            const float er = tr - g->dr[cell], ei = ti - g->di[cell];
            update = how == Adapt::Trial || (tick ^= 1);   // locked: the equaliser has converged, so adapt every second symbol with twice the step
            sr = mu * (er * cs - ei * sn); si = mu * (er * sn + ei * cs);
            const float ph = (ti * g->pr[cell] - tr * g->pi[cell]);
            const double turn = nu + 0.01 * ph;
            theta += turn;
            nu += 1e-5 * ph;
            if (theta > kPi) theta -= 2 * kPi; else if (theta < -kPi) theta += 2 * kPi;
            if (__builtin_expect(turn > -0.06 && turn < 0.06, 1)) {
                const float d = (float)turn, z = d * d, c1 = 1.f - 0.5f * z, s1 = d - d * z * (1.f / 6), c0 = cs;
                cs = c0 * c1 - sn * s1; sn = sn * c1 + c0 * s1;
            } else sinCos(theta, sn, cs);
            qr = tr; qi = ti;
        }
        if (update) {
            int l = 0;
            for (; l + W <= nTaps; l += W) {
                const V u = DVBC_LOAD(ur + l), v = DVBC_LOAD(ui + l);
                DVBC_STORE(wr + l, DVBC_LOAD(wr + l) - u * sr - v * si);
                DVBC_STORE(wi + l, DVBC_LOAD(wi + l) - u * si + v * sr);
            }
            if (W == 8 && l < nTaps) {
                typedef Four::U G;
                const Four::V u = *(const G*)(ur + l), v = *(const G*)(ui + l);
                *(G*)(wr + l) = *(const G*)(wr + l) - u * sr - v * si;
                *(G*)(wi + l) = *(const G*)(wi + l) - u * si + v * sr;
            }
        }
        outR[syms] = qr; outI[syms] = qi;
        syms++;
    }
    s.tau = (double)tau / kOne; s.tnu = tnu; s.agcP = agcP; s.gain = gain; s.theta = theta; s.nu = nu;
    s.prevR = prevR; s.prevI = prevI; s.upos = upos; s.tick = tick;
    return ok ? syms : -1;
}
DVBC_DISPATCH(int, loop, (Loop& s, Adapt how, const Grid* g, float mu, const float* xr, const float* xi, size_t n, int maxSyms, float* zr, float* zi), (s, how, g, mu, xr, xi, n, maxSyms, zr, zi))

int runLoop(Loop& s, Adapt how, const Grid* g, float mu, const float* xr, const float* xi, size_t n, int maxSyms, float* zr, float* zi) {
    return loop(s, how, g, mu, xr, xi, n, maxSyms, zr, zi);
}

// ---------------------------------------------------------------- phase smoothing and decisions

// the decided points of n symbols (a multiple of 8), and their grid cells when asked for
template <class K> DECT2_SIMD_BODY void decideAll(const float* zr, const float* zi, int n, const Grid& g, float* dr, float* di, int* cell) {
    using V = typename K::V; using I = typename K::I; using J = typename K::J;
    constexpr int W = sizeof(V) / sizeof(float);
    const float k = g.k, mid = (float)(g.cells / 2), u2 = 2 * g.unit, u1 = (float)(1 - g.cells) * g.unit;
    const V zero = {}, top = zero + ((float)g.cells - 0.001f);
    int tmp[W];
    for (int i = 0; i < n; i += W) {
        V fx = DVBC_LOAD(zr + i) * k + mid, fy = DVBC_LOAD(zi + i) * k + mid;
        fx = fx > zero ? fx : zero; fx = fx < top ? fx : top;
        fy = fy > zero ? fy : zero; fy = fy < top ? fy : top;
        const I ix = __builtin_convertvector(fx, I), iy = __builtin_convertvector(fy, I);
        if (g.square) {
            DVBC_STORE(dr + i, __builtin_convertvector(ix, V) * u2 + u1);
            DVBC_STORE(di + i, __builtin_convertvector(iy, V) * u2 + u1);
            if (cell) *(J*)(cell + i) = iy * g.cells + ix;
        } else {   // the corners of a cross belong to the nearest point
            int* c = cell ? cell + i : tmp;
            *(J*)c = iy * g.cells + ix;
            for (int q = 0; q < W; q++) { dr[i + q] = g.dr[c[q]]; di[i + q] = g.di[c[q]]; }
        }
    }
}

// one round: from the decisions (dr, di) the phase around every symbol, and the symbols turned by it. gr, gi: room for the products, with eight
// zeros on both sides (a neighbour outside the span counts nothing)
template <class K> DECT2_SIMD_BODY void turnAll(const float* zr, const float* zi, int n, const float* dr, const float* di, float* gr, float* gi, float* outR, float* outI) {
    using V = typename K::V; using I = typename K::I;
    constexpr int W = sizeof(V) / sizeof(float);
    for (int i = 0; i < n; i += W) {
        const V a = DVBC_LOAD(zr + i), b = DVBC_LOAD(zi + i), c = DVBC_LOAD(dr + i), d = DVBC_LOAD(di + i);
        DVBC_STORE(gr + i, a * c + b * d); DVBC_STORE(gi + i, b * c - a * d);
    }
    for (int i = 0; i < n; i += W) {
        const float* p = gr + i; const float* q = gi + i;
        // a Hann window, the centre left out
        const V ar = (DVBC_LOAD(p - 1) + DVBC_LOAD(p + 1)) * 0.97f + (DVBC_LOAD(p - 2) + DVBC_LOAD(p + 2)) * 0.88f + (DVBC_LOAD(p - 3) + DVBC_LOAD(p + 3)) * 0.75f
                   + (DVBC_LOAD(p - 4) + DVBC_LOAD(p + 4)) * 0.59f + (DVBC_LOAD(p - 5) + DVBC_LOAD(p + 5)) * 0.41f;
        const V ai = (DVBC_LOAD(q - 1) + DVBC_LOAD(q + 1)) * 0.97f + (DVBC_LOAD(q - 2) + DVBC_LOAD(q + 2)) * 0.88f + (DVBC_LOAD(q - 3) + DVBC_LOAD(q + 3)) * 0.75f
                   + (DVBC_LOAD(q - 4) + DVBC_LOAD(q + 4)) * 0.59f + (DVBC_LOAD(q - 5) + DVBC_LOAD(q + 5)) * 0.41f;
        const V m = ar * ar + ai * ai + 1e-30f, h = m * 0.5f;
        V g = (V)(0x5f3759df - ((I)m >> 1));   // 1 / sqrt(m): the well-known first guess and three Newton steps
        g = g * (1.5f - h * g * g); g = g * (1.5f - h * g * g); g = g * (1.5f - h * g * g);
        const V a = DVBC_LOAD(zr + i), b = DVBC_LOAD(zi + i);
        DVBC_STORE(outR + i, (a * ar + b * ai) * g); DVBC_STORE(outI + i, (b * ar - a * ai) * g);
    }
}

template <class K> DECT2_SIMD_BODY void smoothBody(const float* zr, const float* zi, const Grid& g, float* dr, float* di, float* gr, float* gi, float* outR, float* outI, int* cell, double* err, double* sig) {
    using V = typename K::V;
    constexpr int W = sizeof(V) / sizeof(float);
    for (int it = 0; it < 3; it++) {
        decideAll<K>(it ? outR : zr, it ? outI : zi, kSpan, g, dr, di, nullptr);
        turnAll<K>(zr, zi, kSpan, dr, di, gr, gi, outR, outI);
    }
    decideAll<K>(outR + kMargin, outI + kMargin, kBlock, g, dr, di, cell);
    for (int i = 0; i < kBlock; i += 16) {
        V e = {}, s = {};
        for (int k = i; k < i + 16; k += W) {
            const V c = DVBC_LOAD(dr + k), d = DVBC_LOAD(di + k), a = DVBC_LOAD(outR + kMargin + k) - c, b = DVBC_LOAD(outI + kMargin + k) - d;
            e += a * a + b * b; s += c * c + d * d;
        }
        float es = 0, ss = 0;
        for (int k = 0; k < W; k++) { es += e[k]; ss += s[k]; }
        err[i / 16] = es; sig[i / 16] = ss;
    }
}
DVBC_DISPATCH(void, smooth, (const float* zr, const float* zi, const Grid& g, float* dr, float* di, float* gr, float* gi, float* outR, float* outI, int* cell, double* err, double* sig),
              (zr, zi, g, dr, di, gr, gi, outR, outI, cell, err, sig))

void Smoother::run(const float* zr, const float* zi, const Grid& g) {
    std::memset(gr_, 0, 8 * sizeof(float)); std::memset(gi_, 0, 8 * sizeof(float));
    std::memset(gr_ + 8 + kSpan, 0, 8 * sizeof(float)); std::memset(gi_ + 8 + kSpan, 0, 8 * sizeof(float));
    smooth(zr, zi, g, dr_, di_, gr_ + 8, gi_ + 8, outR, outI, cell, err, sig);
}

// ---------------------------------------------------------------- bytes

void BytePacker::push(const Grid& g, const int* cell, int n, bool conj, std::vector<uint8_t>& out) {
    const uint8_t* sym = conj ? g.symConj : g.sym;
    const int bits = m;
    const size_t was = out.size();
    out.resize(was + (size_t)(have + n * bits) / 8 + 4);
    uint8_t* o = out.data() + was;
    uint64_t a = acc; int h = have, prev = prevQuad;
    for (int i = 0; i < n; i++) {
        const int s = sym[cell[i]], quad = g.quad[s];
        a = a << bits | (unsigned)(dvbc::iqOf(quad - prev) << (bits - 2) | g.low[s]);
        prev = quad; h += bits;
        if (h >= 32) { h -= 32; const uint32_t v = (uint32_t)(a >> h); o[0] = (uint8_t)(v >> 24); o[1] = (uint8_t)(v >> 16); o[2] = (uint8_t)(v >> 8); o[3] = (uint8_t)v; o += 4; }
    }
    while (h >= 8) { h -= 8; *o++ = (uint8_t)(a >> h); }
    acc = a & 0xFF; have = h; prevQuad = prev;
    out.resize((size_t)(o - out.data()));
}

namespace {
// The remainder of the word by the generator polynomial, a byte of the word at a time (field polynomial 0x11D, roots a^0 .. a^15); the
// coefficient of the highest degree is the lowest byte of r[0]
struct Divider {
    uint64_t row[256][2];
    Divider() {
        auto mul = [](unsigned a, unsigned b) { unsigned r = 0; for (; b; b >>= 1, a = a << 1 ^ (a & 0x80 ? 0x11D : 0)) if (b & 1) r ^= a; return (uint8_t)r; };
        uint8_t gen[17] = {1}, root = 1;
        for (int j = 0; j < 16; j++, root = mul(root, 2)) for (int i = j + 1; i > 0; i--) gen[i] ^= mul(gen[i - 1], root);
        for (unsigned f = 0; f < 256; f++) for (int w = 0; w < 2; w++) {
            row[f][w] = 0;
            for (int b = 0; b < 8; b++) row[f][w] |= (uint64_t)mul(f, gen[1 + 8 * w + b]) << (8 * b);
        }
    }
};
} // namespace

bool rsWordClean(const uint8_t* word) {
    static const Divider d;
    uint64_t r0 = 0, r1 = 0;
    for (int i = 0; i < 204; i++) {
        const uint64_t* f = d.row[r0 & 0xFF];
        r0 = (r0 >> 8 | r1 << 56) ^ f[0];
        r1 = (r1 >> 8 | (uint64_t)word[i] << 56) ^ f[1];
    }
    return (r0 | r1) == 0;
}

} // namespace dvbcdsp
} // namespace dect2
