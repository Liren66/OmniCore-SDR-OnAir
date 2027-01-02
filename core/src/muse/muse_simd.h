// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Eight-lane helpers of the MUSE receiver on top of dect2/dsp/simd.h. Vectors go by reference: a 32-byte vector passed by value has another
// calling convention with and without AVX, and GCC warns about it.
#pragma once
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#if defined(__x86_64__)
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace dect2::muse {

typedef int32_t Vec8i __attribute__((vector_size(32)));

DECT2_SIMD_BODY void load8(Vec8f& r, const float* p) { std::memcpy(&r, p, sizeof r); }
DECT2_SIMD_BODY void store8(float* p, const Vec8f& v) { std::memcpy(p, &v, sizeof v); }
DECT2_SIMD_BODY void abs8(Vec8f& r, const Vec8f& x) { r = (Vec8f)((Vec8i)x & 0x7fffffff); }
// r = m ? a : b
DECT2_SIMD_BODY void pick8(Vec8f& r, const Vec8i& m, const Vec8f& a, const Vec8f& b) { r = (Vec8f)(((Vec8i)a & m) | ((Vec8i)b & ~m)); }
DECT2_SIMD_BODY void min8(Vec8f& r, const Vec8f& a, const Vec8f& b) { pick8(r, (Vec8i)(a < b), a, b); }
DECT2_SIMD_BODY void max8(Vec8f& r, const Vec8f& a, const Vec8f& b) { pick8(r, (Vec8i)(a > b), a, b); }
// the size of a with the sign of s
DECT2_SIMD_BODY void sign8(Vec8f& r, const Vec8f& a, const Vec8f& s) { r = (Vec8f)(((Vec8i)a & 0x7fffffff) | ((Vec8i)s & INT32_MIN)); }
DECT2_SIMD_BODY void sqrt8(Vec8f& r, const Vec8f& x) {
    float v[8];
    store8(v, x);
#if defined(__x86_64__)
    _mm_storeu_ps(v, _mm_sqrt_ps(_mm_loadu_ps(v)));
    _mm_storeu_ps(v + 4, _mm_sqrt_ps(_mm_loadu_ps(v + 4)));
#elif defined(__aarch64__)
    vst1q_f32(v, vsqrtq_f32(vld1q_f32(v)));
    vst1q_f32(v + 4, vsqrtq_f32(vld1q_f32(v + 4)));
#else
    for (float& f : v) f = std::sqrt(f);
#endif
    load8(r, v);
}

} // namespace dect2::muse
