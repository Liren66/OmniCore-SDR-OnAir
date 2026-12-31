// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// From equalised cells to the soft values the Viterbi decoder takes, with the bit interleaver undone, in 16-bit integers: eight cells at a time.
// Not for the hierarchical modes. The same values as demap(), bitDeinterleave() and Viterbi::quantise() give, to one step
// (tests/dvbt/test_dvbt_soft.cpp). The scale needs the mean over a whole block of symbols first, so the cells wait as eight bytes each.
#pragma once
#include "dect2/dvbt/dvbt.h"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <type_traits>
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#define DVBT_SOFT_NEON 1
#elif defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <emmintrin.h>
#define DVBT_SOFT_SSE2 1
#endif

namespace dect2::dvbt::soft {

typedef float F4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));
typedef int16_t S8 __attribute__((vector_size(16)));
typedef uint16_t U8 __attribute__((vector_size(16)));
typedef int8_t B16 __attribute__((vector_size(16)));

// to the nearest integer; the input is within the range of 16 bits
inline I4 nearest(F4 a) {
#if DVBT_SOFT_NEON
    return (I4)vcvtnq_s32_f32((float32x4_t)a);
#elif DVBT_SOFT_SSE2
    return (I4)_mm_cvtps_epi32((__m128)a);
#else
    I4 r;
    for (int l = 0; l < 4; l++) r[l] = (int32_t)(a[l] + (a[l] < 0 ? -0.5f : 0.5f));
    return r;
#endif
}
// the lower halves of eight numbers of 32 bits, all within the range of 16
inline S8 narrow(I4 a, I4 b) {
#if DVBT_SOFT_SSE2
    return (S8)_mm_packs_epi32((__m128i)a, (__m128i)b);
#else
    return __builtin_shufflevector((S8)a, (S8)b, 0, 2, 4, 6, 8, 10, 12, 14);
#endif
}
// a w / 65536 / 2^Fine to the nearest integer; 0 <= w
template <int Fine> inline S8 mulHigh(S8 a, S8 w) {
#if DVBT_SOFT_NEON
    return (S8)vrshrq_n_s16(vqdmulhq_s16((int16x8_t)a, (int16x8_t)w), Fine + 1);
#elif DVBT_SOFT_SSE2
    return (S8)_mm_srai_epi16(_mm_add_epi16(_mm_mulhi_epi16((__m128i)a, (__m128i)w), _mm_set1_epi16(1 << (Fine - 1))), Fine);
#else
    S8 r;
    for (int l = 0; l < 8; l++) r[l] = (int16_t)((((int32_t)a[l] * w[l] >> 16) + (1 << (Fine - 1))) >> Fine);
    return r;
#endif
}
inline bool anyOver(F4 a, F4 most) {
#if DVBT_SOFT_NEON
    return vmaxvq_f32((float32x4_t)a) > most[0];
#elif DVBT_SOFT_SSE2
    return _mm_movemask_ps(_mm_cmpgt_ps((__m128)a, (__m128)most)) != 0;
#else
    return a[0] > most[0] || a[1] > most[0] || a[2] > most[0] || a[3] > most[0];
#endif
}
inline B16 bytes(S8 a, S8 b) {   // all within the range of 8 bits
#if DVBT_SOFT_SSE2
    return (B16)_mm_packs_epi16((__m128i)a, (__m128i)b);
#else
    return __builtin_shufflevector((B16)a, (B16)b, 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30);
#endif
}
template <class V> inline V larger(V a, V b) { return a > b ? a : b; }
template <class V> inline V smaller(V a, V b) { return a < b ? a : b; }
template <class V, class T> inline V load(const T* p) { V v; std::memcpy(&v, p, sizeof v); return v; }
template <class V, class T> inline void store(T* p, V v) { std::memcpy(p, &v, sizeof v); }

// Half the distance between two levels of an axis is 1 of the units used here: kOne steps of the integers. The levels are 1, 3, 5, 7.
template <int Bits> struct Scale;
template <> struct Scale<1> { static constexpr float kNorm = 2.f; static constexpr int kOne = 4096; };
template <> struct Scale<2> { static constexpr float kNorm = 10.f; static constexpr int kOne = 2048; };
template <> struct Scale<3> { static constexpr float kNorm = 42.f; static constexpr int kOne = 512; };

// A cell in eight bytes: the two axes in 16 bits each (as far as demap()'s table goes), then 1 / (2 noise) as a float
template <int Bits> inline void pack(const cf32* cells, const float* n0, int count, uint64_t* out) {
    const float root = __builtin_sqrtf(Scale<Bits>::kNorm), one = root * (float)Scale<Bits>::kOne;
    const float top = ((float)(1 << Bits) - 1.f) * (float)Scale<Bits>::kOne + 1.2f * one;
    const F4 zero{}, hi = zero + top, lo = zero - top, tiny = zero + 1e-9f;
    const float* p = reinterpret_cast<const float*>(cells);
    for (int c = 0; c + 4 <= count; c += 4) {
        const F4 a = smaller(larger(load<F4>(p + 2 * c) * one, lo), hi), b = smaller(larger(load<F4>(p + 2 * c + 4) * one, lo), hi);
        const F4 n = load<F4>(n0 + c) * 2.f, w = 1.f / larger(n, tiny);
        const I4 y = (I4)narrow(nearest(a), nearest(b));
        store(out + c, __builtin_shufflevector(y, (I4)w, 0, 4, 1, 5));
        store(out + c + 2, __builtin_shufflevector(y, (I4)w, 2, 6, 3, 7));
    }
}

// the axes and weights of eight cells
struct Eight { S8 axis[2]; F4 w[2]; };
inline Eight unpack(const uint64_t* p) {
    const I4 a = load<I4>(p), b = load<I4>(p + 2), c = load<I4>(p + 4), d = load<I4>(p + 6);
    const I4 u = __builtin_shufflevector(a, b, 0, 2, 4, 6), v = __builtin_shufflevector(c, d, 0, 2, 4, 6);
    Eight e;
#if DVBT_SOFT_SSE2
    e.axis[0] = narrow((u << 16) >> 16, (v << 16) >> 16); e.axis[1] = narrow(u >> 16, v >> 16);
#else
    e.axis[0] = __builtin_shufflevector((S8)u, (S8)v, 0, 2, 4, 6, 8, 10, 12, 14); e.axis[1] = __builtin_shufflevector((S8)u, (S8)v, 1, 3, 5, 7, 9, 11, 13, 15);
#endif
    e.w[0] = (F4)__builtin_shufflevector(a, b, 1, 3, 5, 7); e.w[1] = (F4)__builtin_shufflevector(c, d, 1, 3, 5, 7);
    return e;
}

// What each bit of an axis gains from 0 over 1: a quarter of the difference of the squared distances to the nearest level of either kind
template <int Bits> inline void gains(S8 y, S8* g) {
    constexpr int16_t one = Scale<Bits>::kOne;
    const S8 zero{};
    if constexpr (Bits == 1) g[0] = y;
    else {
        const S8 a = larger(y, zero - y), sign = y < zero;
        S8 over = larger(a - (int16_t)(2 * one), zero);
        if constexpr (Bits == 2) g[1] = a - (int16_t)(2 * one);
        else {
            const S8 past6 = larger(a - (int16_t)(6 * one), zero), mid = a - (int16_t)(4 * one);
            over += larger(mid, zero) + past6;
            g[1] = mid + past6 - larger((int16_t)(2 * one) - a, zero);
            g[2] = larger(mid, zero - mid) - (int16_t)(2 * one);
        }
        g[0] = y + ((over ^ sign) - sign);
    }
}

// What a gain times a cell's weight has to be multiplied with to be a LLR
template <int Bits> constexpr float unit() { return 4.f / (Scale<Bits>::kNorm * (float)Scale<Bits>::kOne); }

// The mean of |LLR| over all cells, as the plain way takes it
template <int Bits> inline double mean(const uint64_t* cells, size_t count) {
    double sum = 0; size_t n = 0;
    F4 part{}; int in = 0;
    for (size_t c = 0; c + 8 <= count; c += 8, n += 8) {
        const Eight e = unpack(cells + c);
        F4 lo{}, hi{};
        for (const S8 y : e.axis) {
            S8 g[Bits]; gains<Bits>(y, g);
            U8 s{};
            for (const S8 v : g) s += (U8)larger(v, S8{} - v);   // (below 65536 for all three: 47 + 20 + 9 half distances)
            const U8 none{};
            const I4 a = (I4)__builtin_shufflevector(s, none, 0, 8, 1, 9, 2, 10, 3, 11), b = (I4)__builtin_shufflevector(s, none, 4, 12, 5, 13, 6, 14, 7, 15);
            lo += __builtin_convertvector(a, F4); hi += __builtin_convertvector(b, F4);
        }
        part += lo * e.w[0] + hi * e.w[1];
        if (++in == 64) { sum += (double)part[0] + part[1] + part[2] + part[3]; part = F4{}; in = 0; }
    }
    sum += (double)part[0] + part[1] + part[2] + part[3];
    return n ? sum * unit<Bits>() / ((double)n * 2 * Bits) : 0;
}

constexpr int kSlack = 32;   // what bits() writes behind its last value

// The soft values of whole blocks of 126 cells: LLR scale, rounded and limited, in the order of the coded bits. count: a multiple of 504.
// The weights go in steps of 1 / 2^Fine: in a deep notch they are a few units only, and rounded to whole ones they cost 16-QAM 3/4 one packet in
// 500 at the threshold on a 0 dB echo. A cell too strong for that takes a 16th of its weight and 16 times its gains, as far as 16 bits go: where
// they end the value is beyond the limit anyway (2047 32768 / 2^Fine / 65536 >= limit).
template <int Bits, int Fine> inline void bits(const uint64_t* cells, size_t count, float scale, int limit, int8_t* out) {
    constexpr int V = 2 * Bits, kSpan = 504;
    static constexpr int kFrom[6] = {0, 63, 21, 84, 105, 42};   // the cell that gives branch e its first value: 126 less the shift of its interleaver
    int8_t rows[6][kSpan + 16];
    const float k = scale * unit<Bits>() * 65536.f * (float)(1 << Fine);
    const F4 most = F4{} + 32767.f;
    const S8 end = S8{} + (int16_t)2047;
    const S8 hi = S8{} + (int16_t)limit, lo = S8{} - (int16_t)limit;
    for (size_t at = 0; at + kSpan <= count; at += kSpan) {
        for (int c = 0; c < kSpan; c += 8) {
            const Eight e = unpack(cells + at + c);
            const F4 w0 = e.w[0] * k, w1 = e.w[1] * k;
            S8 w = narrow(nearest(smaller(w0, most)), nearest(smaller(w1, most)));
            S8 g[2][Bits];
            gains<Bits>(e.axis[0], g[0]); gains<Bits>(e.axis[1], g[1]);
            if (anyOver(larger(w0, w1), most)) {   // rare: 6 dB over the mean and more
                const S8 strong = narrow(w0 > most, w1 > most);
                w = (w & ~strong) | (narrow(nearest(smaller(w0 * 0.0625f, most)), nearest(smaller(w1 * 0.0625f, most))) & strong);
                for (auto& axis : g) for (S8& v : axis) v = (v & ~strong) | (smaller(larger(v, S8{} - end), end) * (int16_t)16 & strong);
            }
            for (int j = 0; j < Bits; j++) {   // the bits of the two axes take turns
                const B16 q = bytes(smaller(larger(mulHigh<Fine>(g[0][j], w), lo), hi), smaller(larger(mulHigh<Fine>(g[1][j], w), lo), hi));
                std::memcpy(rows[2 * j] + c, &q, 8); std::memcpy(rows[2 * j + 1] + c, reinterpret_cast<const char*>(&q) + 8, 8);
            }
        }
        // All shifts are multiples of 21: a sixth of a block at a time every branch is read straight on. The three cells too many are written over.
        for (int b = 0; b < kSpan; b += 126) for (int s = 0; s < 126; s += 21, out += 21 * V) {
            const int8_t* r[V];
            for (int j = 0; j < V; j++) { const int e = j / Bits + 2 * (j % Bits); r[j] = rows[e] + b + (s + kFrom[e]) % 126; }
            int8_t* o = out;
            for (int i = 0; i < 24; i += 8, o += 8 * V) {
                S8 pair[Bits];
                for (int j = 0; j < Bits; j++) {
                    B16 x{}, y{};
                    std::memcpy(&x, r[2 * j] + i, 8); std::memcpy(&y, r[2 * j + 1] + i, 8);
                    pair[j] = (S8)__builtin_shufflevector(x, y, 0, 16, 1, 17, 2, 18, 3, 19, 4, 20, 5, 21, 6, 22, 7, 23);
                }
                if constexpr (Bits == 1) store(o, pair[0]);
                else if constexpr (Bits == 2) {
                    store(o, __builtin_shufflevector(pair[0], pair[1], 0, 8, 1, 9, 2, 10, 3, 11));
                    store(o + 16, __builtin_shufflevector(pair[0], pair[1], 4, 12, 5, 13, 6, 14, 7, 15));
                } else {
#if DVBT_SOFT_NEON
                    const uint16x8x3_t t = {{(uint16x8_t)pair[0], (uint16x8_t)pair[1], (uint16x8_t)pair[2]}};
                    vst3q_u16(reinterpret_cast<uint16_t*>(o), t);
#else
                    const S8 none{};
                    const I4 a = (I4)__builtin_shufflevector(pair[0], pair[1], 0, 8, 1, 9, 2, 10, 3, 11), c = (I4)__builtin_shufflevector(pair[0], pair[1], 4, 12, 5, 13, 6, 14, 7, 15);
                    const I4 u = (I4)__builtin_shufflevector(pair[2], none, 0, 8, 1, 9, 2, 10, 3, 11), v = (I4)__builtin_shufflevector(pair[2], none, 4, 12, 5, 13, 6, 14, 7, 15);
                    const I4 cell[4] = {__builtin_shufflevector(a, u, 0, 4, 1, 5), __builtin_shufflevector(a, u, 2, 6, 3, 7), __builtin_shufflevector(c, v, 0, 4, 1, 5), __builtin_shufflevector(c, v, 2, 6, 3, 7)};
                    for (int q = 0; q < 4; q++) { std::memcpy(o + 12 * q, &cell[q], 8); std::memcpy(o + 12 * q + 6, reinterpret_cast<const char*>(&cell[q]) + 8, 8); }   // six bytes each, the next one over the two behind
#endif
                }
            }
        }
    }
}

template <class F> inline auto withBits(int mod, F f) {
    return mod == kQpsk ? f(std::integral_constant<int, 1>()) : mod == k16Qam ? f(std::integral_constant<int, 2>()) : f(std::integral_constant<int, 3>());
}
inline void packCells(int mod, const cf32* cells, const float* n0, int count, uint64_t* out) { withBits(mod, [&](auto b) { pack<b()>(cells, n0, count, out); }); }
inline double meanLlr(int mod, const uint64_t* cells, size_t count) { return withBits(mod, [&](auto b) { return mean<b()>(cells, count); }); }
inline void softBits(int mod, const uint64_t* cells, size_t count, float scale, int limit, int8_t* out) { withBits(mod, [&](auto b) {
    if (limit < 127) bits<b(), 5>(cells, count, scale, limit, out); else bits<b(), 3>(cells, count, scale, limit, out);
}); }

} // namespace dect2::dvbt::soft
