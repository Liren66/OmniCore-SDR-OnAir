// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the nRF24 receiver: the power behind a filter that sits beside the centre of the band, a short symmetric filter over a burst,
// and a running sum. Four values a vector on SSE2 and NEON, eight with AVX2.
#pragma once
#include "dect2/dsp/simd.h"
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace nrf24vec {

typedef float Vec4f __attribute__((vector_size(16)));
#define NV_LOAD(p) ({ V v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++

// out[j] = the power of the sum of (cr, ci)[t] x[j hop + t] over t < nT / 2, x interleaved. cr and ci hold every tap twice; nT, their length, is a
// multiple of 8.
template <class V> DECT2_SIMD_BODY void bandPowerBody(const float* x, int hop, const float* cr, const float* ci, int nT, float* out, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (int j = 0; j < n; j++) {
        const float* s = x + 2 * (ptrdiff_t)hop * j;
        V a = {}, b = {};
        for (int t = 0; t < nT; t += L) { const V v = NV_LOAD(s + t); a += v * NV_LOAD(cr + t); b += v * NV_LOAD(ci + t); }
        float p[L], q[L];
        std::memcpy(p, &a, sizeof a); std::memcpy(q, &b, sizeof b);
        float re = 0, im = 0;
        for (int k = 0; k < L; k += 2) { re += p[k] - q[k + 1]; im += p[k + 1] + q[k]; }
        out[j] = re * re + im * im;
    }
}

// out[i] = the sum of h[t] x[i + t] over t < 2 half + 1, h symmetric; h[0] is the middle tap here. The caller leaves room for 8 values behind both.
template <class V> DECT2_SIMD_BODY void symFirBody(const float* __restrict x, const float* __restrict h, int half, float* __restrict out, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (int i = 0; i < n; i += L) {
        const float* m = x + i + half;
        V s = NV_LOAD(m) * h[0];
        for (int t = 1; t <= half; t++) s += (NV_LOAD(m - t) + NV_LOAD(m + t)) * h[t];
        std::memcpy(out + i, &s, sizeof s);
    }
}

#ifdef DECT2_X86_DISPATCH
#define NV_DISPATCH(name, params, args) \
    DECT2_AVX2_TARGET inline void name##Avx2 params { name##Body<Vec8f> args; } \
    inline void name params { if (cpuHasAvx2()) name##Avx2 args; else name##Body<Vec4f> args; }
#else
#define NV_DISPATCH(name, params, args) inline void name params { name##Body<Vec4f> args; }
#endif
NV_DISPATCH(bandPower, (const float* x, int hop, const float* cr, const float* ci, int nT, float* out, int n), (x, hop, cr, ci, nT, out, n))
NV_DISPATCH(symFir, (const float* x, const float* h, int half, float* out, int n), (x, h, half, out, n))
#undef NV_DISPATCH
#undef NV_LOAD

// out[i] = a[i] + b[i - lag], with nothing before b[0]
DECT2_SIMD_BODY void addLaggedBody(const float* __restrict a, const float* __restrict b, int lag, float* __restrict out, int n) {
    const int head = lag < n ? lag : n;
    for (int i = 0; i < head; i++) out[i] = a[i];
    for (int i = head; i < n; i++) out[i] = a[i] + b[i - lag];
}
DECT2_AVX2_DISPATCH(inline void, addLagged, (const float* a, const float* b, int lag, float* out, int n), (a, b, lag, out, n))

} // namespace nrf24vec
} // namespace dect2
