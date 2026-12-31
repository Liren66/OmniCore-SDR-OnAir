// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The front end of gfsk_front.h (the same mixer, filter and output instants) for receivers that wait for a burst: the filter's power is worked
// out at a rate that just holds its band, and the output samples themselves only where the receiver asks for them.
#pragma once
#include "gfsk_front.h"
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2 {
namespace gfskvec {

typedef float Vec4f __attribute__((vector_size(16)));

#define GFSK_LOAD(p) ({ V v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++
template <class V> DECT2_SIMD_BODY float laneSum(const V& v) {
    float t[sizeof(V) / sizeof(float)], s = 0;
    std::memcpy(t, &v, sizeof v);
    for (float x : t) s += x;
    return s;
}

// x[i] times the phase (tc, ts)[i] times (pr, pi)
DECT2_SIMD_BODY void mixBody(const float* __restrict x, const float* __restrict tc, const float* __restrict ts, float pr, float pi, float* __restrict re, float* __restrict im, int n) {
    for (int i = 0; i < n; i++) {
        const float a = x[2 * i], b = x[2 * i + 1], c = tc[i] * pr - ts[i] * pi, s = tc[i] * pi + ts[i] * pr;
        re[i] = a * c - b * s; im[i] = a * s + b * c;
    }
}
DECT2_AVX2_DISPATCH(inline void, mix, (const float* x, const float* tc, const float* ts, float pr, float pi, float* re, float* im, int n), (x, tc, ts, pr, pi, re, im, n))

// the sum of re^2 + im^2: not finite when a value is not
template <class V> DECT2_SIMD_BODY float energyBody(const float* re, const float* im, int n) {
    constexpr int N = sizeof(V) / sizeof(float);
    V a = {}, b = {};
    int i = 0;
    for (; i + N <= n; i += N) { const V r = GFSK_LOAD(re + i), m = GFSK_LOAD(im + i); a += r * r; b += m * m; }
    float s = laneSum<V>(a + b);
    for (; i < n; i++) s += re[i] * re[i] + im[i] * im[i];
    return s;
}

// The filter with its first tap at the places idx[j]: (or, oi)[j] = the sum of h[t] (re, im)[idx[j] + t] over t < nT. Two places at a time, two
// sums each, so that no sum waits for the one before.
template <class V> DECT2_SIMD_BODY void firAtBody(const float* re, const float* im, const float* h, int nT, const int32_t* idx, float* outRe, float* outIm, int n) {
    constexpr int N = sizeof(V) / sizeof(float);
    for (int j = 0; j < n; j += 2) {
        const int j2 = j + 1 < n ? j + 1 : j;
        const float *r0 = re + idx[j], *i0 = im + idx[j], *r1 = re + idx[j2], *i1 = im + idx[j2];
        V a0 = {}, a1 = {}, b0 = {}, b1 = {}, c0 = {}, c1 = {}, d0 = {}, d1 = {};
        int t = 0;
        for (; t + 2 * N <= nT; t += 2 * N) {
            const V h0 = GFSK_LOAD(h + t), h1 = GFSK_LOAD(h + t + N);
            a0 += GFSK_LOAD(r0 + t) * h0; a1 += GFSK_LOAD(r0 + t + N) * h1;
            b0 += GFSK_LOAD(i0 + t) * h0; b1 += GFSK_LOAD(i0 + t + N) * h1;
            c0 += GFSK_LOAD(r1 + t) * h0; c1 += GFSK_LOAD(r1 + t + N) * h1;
            d0 += GFSK_LOAD(i1 + t) * h0; d1 += GFSK_LOAD(i1 + t + N) * h1;
        }
        float a = laneSum<V>(a0 + a1), b = laneSum<V>(b0 + b1), c = laneSum<V>(c0 + c1), d = laneSum<V>(d0 + d1);
        for (; t < nT; t++) { a += r0[t] * h[t]; b += i0[t] * h[t]; c += r1[t] * h[t]; d += i1[t] * h[t]; }
        outRe[j] = a; outIm[j] = b; outRe[j2] = c; outIm[j2] = d;
    }
}

// Four floats a vector on SSE2 and NEON, eight with AVX2 (g++ splits a vector the processor does not have badly)
#ifdef DECT2_X86_DISPATCH
#define GFSK_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET inline ret name##Avx2 params { return name##Body<Vec8f> args; } \
    inline ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Vec4f> args; }
#else
#define GFSK_DISPATCH(ret, name, params, args) inline ret name params { return name##Body<Vec4f> args; }
#endif
GFSK_DISPATCH(float, energy, (const float* re, const float* im, int n), (re, im, n))
GFSK_DISPATCH(void, firAt, (const float* re, const float* im, const float* h, int nT, const int32_t* idx, float* outRe, float* outIm, int n), (re, im, h, nT, idx, outRe, outIm, n))
#undef GFSK_DISPATCH
#undef GFSK_LOAD

} // namespace gfskvec

struct GfskBlockFront {
    static constexpr int kBlock = 1024;       // input samples a call of take(), at most
    static constexpr double kPowerRate = 2.3e6;   // the filter passes +-0.65 MHz and is down to nothing at +-0.8 MHz (at 13 taps per Msps): its power
                                                  // needs no more samples a second than this

    GfskFront f;                              // the filter, the mixer's phase, the output step, the samples in
    int decim = 1;                            // input samples per power value
    int64_t powers = 0;                       // power values so far: number q belongs to input sample q decim
    std::vector<float> tc, ts;                // the mixer's phase over a block
    std::vector<std::complex<double>> turn;   // ... in double precision: turn[n] takes the phase over n samples
    std::vector<float> br, bi;                // the mixed input; br[0] is input sample `first`
    int64_t first = 0;
    int len = 0, keep = 0;
    std::vector<float> yr, yi;                // filter outputs
    std::vector<int32_t> idx;
    std::vector<cf32> clean;

    // samples() reaches back `history` outputs from the newest input sample
    void start(double rate, double offset, double outRate, double lengthPerMsps, int history) {
        f.start(rate, offset, outRate, lengthPerMsps);
        decim = std::max(1, (int)(rate / kPowerRate));
        powers = 0;
        turn.assign((size_t)kBlock + 1, 1.0);
        for (int i = 1; i <= kBlock; i++) turn[(size_t)i] = i % 64 ? turn[(size_t)i - 1] * f.loStep : std::polar(1.0, std::arg(f.loStep) * i);
        tc.resize((size_t)kBlock); ts.resize((size_t)kBlock);
        for (size_t i = 0; i < (size_t)kBlock; i++) { tc[i] = (float)turn[i].real(); ts[i] = (float)turn[i].imag(); }
        keep = (int)std::ceil(history * f.step) + f.L + decim;
        br.assign((size_t)(2 * keep + 8 * kBlock), 0.f); bi = br;
        first = -keep; len = keep;            // silence before the first sample
    }

    // n input samples (kBlock at most; one that is not finite counts as 0). Writes the filter's power at every decim-th input sample to pw (room for
    // kBlock values) and returns their number. `power` grows by the power of the input.
    int take(const cf32* x, int n, float* pw, double& power) {
        if (len + n > (int)br.size()) {
            const int drop = len - keep;
            for (auto* v : {&br, &bi}) std::memmove(v->data(), v->data() + drop, (size_t)keep * sizeof(float));
            first += drop; len = keep;
        }
        float *re = br.data() + len, *im = bi.data() + len;
        const float cr = (float)f.lo.real(), ci = (float)f.lo.imag();
        gfskvec::mix(reinterpret_cast<const float*>(x), tc.data(), ts.data(), cr, ci, re, im, n);
        const float e = gfskvec::energy(re, im, n);   // the mixer does not change the power
        if (std::isfinite(e)) power += e;
        else {
            clean.assign(x, x + n);
            for (cf32& v : clean) {
                if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = 0;
                power += (double)v.real() * v.real() + (double)v.imag() * v.imag();
            }
            gfskvec::mix(reinterpret_cast<const float*>(clean.data()), tc.data(), ts.data(), cr, ci, re, im, n);
        }
        f.lo *= turn[(size_t)n]; f.lo /= std::abs(f.lo);
        len += n; f.nIn += n;
        int m = 0;
        room((size_t)n);
        for (int64_t s = powers * decim; s < f.nIn; s += decim) idx[(size_t)m++] = place(s);
        gfskvec::firAt(br.data(), bi.data(), f.taps.data(), f.L, idx.data(), yr.data(), yi.data(), m);
        for (int j = 0; j < m; j++) pw[j] = yr[(size_t)j] * yr[(size_t)j] + yi[(size_t)j] * yi[(size_t)j];
        powers += m;
        return m;
    }

    // true when output number k can be worked out
    bool ready(int64_t k) const { return (double)k * f.step + 1 < (double)(f.nIn - 1); }

    // n output samples from number k on (interpolated between two filter outputs, as GfskFront does it)
    void samples(int64_t k, int n, float* re, float* im) {
        room((size_t)(2 * n));
        const auto split = [&](int j, float& fr) {
            const double t = (double)(k + j) * f.step;
            const int64_t s = (int64_t)std::floor(t);
            fr = (float)(t - (double)s);
            return s;
        };
        float fr;
        const bool all = f.step < 2;          // the pairs share most of their filter outputs: each once
        const int64_t s0 = split(0, fr);
        int m = 0;
        if (all) for (const int64_t e = split(n - 1, fr) + 1; s0 + m <= e; m++) { room((size_t)m + 1); idx[(size_t)m] = place(s0 + m); }
        else for (int j = 0; j < n; j++) { const int32_t p = place(split(j, fr)); idx[(size_t)m++] = p; idx[(size_t)m++] = p + 1; }
        gfskvec::firAt(br.data(), bi.data(), f.taps.data(), f.L, idx.data(), yr.data(), yi.data(), m);
        for (int j = 0; j < n; j++) {
            const int64_t s = split(j, fr);
            const size_t i = all ? (size_t)(s - s0) : (size_t)(2 * j);
            if (fr < 1e-6f) fr = 0;
            re[j] = yr[i] * (1 - fr) + yr[i + 1] * fr; im[j] = yi[i] * (1 - fr) + yi[i + 1] * fr;
        }
    }

private:
    int32_t place(int64_t s) const { return (int32_t)(s - (f.L - 1) - first); }   // where the filter for input sample s begins
    void room(size_t n) { if (idx.size() < n) { idx.resize(n); yr.resize(n); yi.resize(n); } }
};

} // namespace dect2
