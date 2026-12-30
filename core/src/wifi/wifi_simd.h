// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Small pieces the block loops of the Wi-Fi receivers share (wifi_rx.cpp, wifi_ofdm_rx.cpp, wifi_ofdm.cpp).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstdint>
#if defined(__x86_64__)
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace dect2::wifi {

// Samples beyond this are taken for broken and count as zero: the squares of the correlation sums stay finite in float
constexpr float kMaxSample = 1e8f;
inline void copyClean(const cf32* x, size_t n, cf32* out) {
    const float* in = reinterpret_cast<const float*>(x);
    float* o = reinterpret_cast<float*>(out);
    for (size_t i = 0; i < n; i++) {
        const float re = in[2 * i], im = in[2 * i + 1];
        const bool ok = ((int)(std::fabs(re) <= kMaxSample) & (int)(std::fabs(im) <= kMaxSample)) != 0;   // false for a value that is not a number; && would keep the loop from being vectorised
        o[2 * i] = ok ? re : 0.f; o[2 * i + 1] = ok ? im : 0.f;
    }
}

// Bit k: v[k] < 0 (the sign bit), k = 0 .. 7
inline __attribute__((always_inline)) unsigned signBits8(const float* v) {
#if defined(__x86_64__)
    return (unsigned)_mm_movemask_ps(_mm_loadu_ps(v)) | (unsigned)_mm_movemask_ps(_mm_loadu_ps(v + 4)) << 4;
#elif defined(__aarch64__)
    static const uint16_t w[8] = {1, 2, 4, 8, 16, 32, 64, 128};
    const uint32x4_t a = vcltzq_f32(vld1q_f32(v)), b = vcltzq_f32(vld1q_f32(v + 4));
    return vaddvq_u16(vandq_u16(vcombine_u16(vmovn_u32(a), vmovn_u32(b)), vld1q_u16(w)));
#else
    unsigned r = 0;
    for (int k = 0; k < 8; k++) r |= (unsigned)(v[k] < 0) << k;
    return r;
#endif
}

} // namespace dect2::wifi
