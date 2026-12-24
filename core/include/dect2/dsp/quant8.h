// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The 8-bit converter of a radio, for generated signals: x in -1..1 to the nearest of 256 levels, halves away from zero (std::round's rule).
// std::round is a library call per value on x86 without SSE4.1 and keeps a loop from vectorising; this gives the same value for every input.
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <complex>
#include <cstddef>

namespace dect2 {

inline float quant8(float x) {
    const float v = std::min(127.f, std::max(-128.f, x * 128.f));
    const float t = (float)(int)v, d = v - t;   // both exact: |v| <= 128
    return (t + (d >= 0.5f ? 1.f : 0.f) - (d <= -0.5f ? 1.f : 0.f)) * (1.f / 128.f);
}

// n samples times gain through the converter
DECT2_SIMD_BODY void quant8RunBody(float* f, size_t n, float gain) { for (size_t i = 0; i < n; i++) f[i] = quant8(f[i] * gain); }
DECT2_AVX2_DISPATCH(inline void, quant8Run, (float* f, size_t n, float gain), (f, n, gain))
inline void quant8(std::complex<float>* x, size_t n, float gain = 1.f) { quant8Run(reinterpret_cast<float*>(x), 2 * n, gain); }

}  // namespace dect2
