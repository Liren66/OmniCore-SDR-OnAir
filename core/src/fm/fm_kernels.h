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

#define FMK_LOAD(T, p) ({ T v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++
#define FMK_STORE(p, v) do { const auto s_ = (v); std::memcpy((p), &s_, sizeof s_); } while (0)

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

} // namespace fmk
} // namespace dect2
