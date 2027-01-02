// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// One step of the K = 7 rate 1/2 Viterbi decoder (polynomials 0x4F / 0x6D, soft values > 0 are a 1), shared by the satellite receivers.
// The 32 butterflies in four groups of eight 16-bit lanes (compiler vector extension: NEON, SSE2 or AVX where there is one, plain scalar code
// elsewhere). Both polynomials have their first and last tap set, so the four branches of a butterfly are one value x with two signs.
// Tie rule: the upper branch wins only when strictly greater.
#pragma once
#include <cstdint>
#include <cstring>

namespace dect2::vit27 {

typedef int16_t V8 __attribute__((vector_size(16)));

struct Signs {
    alignas(16) int16_t a[32], b[32];
    Signs() {
        for (int j = 0; j < 32; j++) {
            const auto par = [](unsigned x) { int p = 0; for (; x; x >>= 1) p ^= (int)(x & 1); return p; };
            a[j] = par((unsigned)(j << 1) & 0x4F) ? 1 : -1;
            b[j] = par((unsigned)(j << 1) & 0x6D) ? 1 : -1;
        }
    }
};
inline const Signs& signs() { static const Signs s; return s; }

// The survivors of a step: dec[j] holds bit 0 for state 2j and bit 1 for state 2j + 1 (1: from state j + 32)
constexpr int kDecisions = 32;
inline int previous(const int16_t* dec, int s) { return (s >> 1) | (((dec[s >> 1] >> (s & 1)) & 1) << 5); }

// m: 64 metrics, new ones written in place
inline void step(const Signs& sg, int16_t* m, int16_t* dec, int soft0, int soft1) {
    const int16_t A = (int16_t)soft0, B = (int16_t)soft1;
    V8 lo[4], hi[4];
    std::memcpy(lo, m, 64); std::memcpy(hi, m + 32, 64);   // all the old metrics first: the new ones overwrite them
    for (int g = 0; g < 4; g++) {
        V8 sa, sb;
        std::memcpy(&sa, sg.a + 8 * g, 16); std::memcpy(&sb, sg.b + 8 * g, 16);
        const V8 x = sa * A + sb * B;
        const V8 c0 = lo[g] + x, c1 = hi[g] - x, c2 = lo[g] - x, c3 = hi[g] + x;
        const V8 m0 = c1 > c0, m1 = c3 > c2;                 // -1 where the upper branch wins
        const V8 e = (m0 & c1) | (~m0 & c0), o = (m1 & c3) | (~m1 & c2), d = (m0 & 1) | (m1 & 2);
        std::memcpy(dec + 8 * g, &d, 16);
        int16_t* out = m + 16 * g;
#if defined(__clang__) || (defined(__GNUC__) && __GNUC__ >= 12)
        const V8 z0 = __builtin_shufflevector(e, o, 0, 8, 1, 9, 2, 10, 3, 11), z1 = __builtin_shufflevector(e, o, 4, 12, 5, 13, 6, 14, 7, 15);
        std::memcpy(out, &z0, 16); std::memcpy(out + 8, &z1, 16);
#else
        for (int i = 0; i < 8; i++) { out[2 * i] = e[i]; out[2 * i + 1] = o[i]; }
#endif
    }
}

} // namespace dect2::vit27
