// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The message indicator of an encrypted DMR call as the voice bursts themselves carry it, for a listener who missed the PI header (late entry),
// and the algorithm and key number in the centre of burst F. Nothing here is secret or touches a key: both are sent in the clear.
//
// Not an ETSI standard. The layout follows the open-source decoder DSD-FME (src/dmr_le.c, ISC licence, credited in THIRD_PARTY.md): the first four
// C3 bits of each of the 18 vocoder frames of a superframe are replaced by a piece of three Golay (24,12) words. Bursts A..C hold the 36 data
// bits (the 32-bit indicator and its CRC-4), D..F the check bits. The indicator is the one of the NEXT superframe.
#pragma once
#include "dect2/dmr/dmr_fec.h"
#include "dect2/voice/vocoder_fec.h"
#include <cstdint>

namespace dect2 {
namespace dmr {

inline unsigned miCrc4(uint32_t mi) {   // x^4 + x + 1, inverted
    unsigned r = 0;
    for (int i = 31; i >= 0; i--) { const unsigned fb = ((r >> 3) ^ (mi >> i)) & 1; r = ((r << 1) & 0xF) ^ (fb ? 3u : 0u); }
    return r ^ 0xF;
}
// 24-bit word: data in bits 23..12, the 11 check bits of the Golay (23,12) code in 11..1, even parity in bit 0
inline uint32_t miWord(unsigned data12) {
    const uint32_t w = (voicefec::golay23Encode(data12) & 0x7FFFFF) << 1;
    return w | (uint32_t)(popcount32(w) & 1);
}
// nib[burst][frame]: the four bits each vocoder frame carries
inline void miEncode(uint32_t mi, uint8_t nib[6][3]) {
    const uint64_t v = (uint64_t)mi << 4 | miCrc4(mi);
    uint64_t chk = 0;
    for (int j = 0; j < 3; j++) chk = chk << 12 | (miWord((unsigned)(v >> (24 - 12 * j)) & 0xFFF) & 0xFFF);
    for (int f = 0; f < 3; f++) for (int b = 0; b < 3; b++) {
        const int sh = 32 - 4 * (3 * f + b);
        nib[b][f] = (uint8_t)(v >> sh & 15);
        nib[b + 3][f] = (uint8_t)(chk >> sh & 15);
    }
}
// the number of bits corrected, or -1: a word beyond repair or a wrong CRC
inline int miDecode(const uint8_t nib[6][3], uint32_t& mi) {
    uint64_t v = 0, chk = 0, out = 0;
    for (int f = 0; f < 3; f++) for (int b = 0; b < 3; b++) { v = v << 4 | (nib[b][f] & 15u); chk = chk << 4 | (nib[b + 3][f] & 15u); }
    int total = 0;
    for (int j = 0; j < 3; j++) {
        const uint32_t rx = (uint32_t)(v >> (24 - 12 * j) & 0xFFF) << 12 | (uint32_t)(chk >> (24 - 12 * j) & 0xFFF);
        int best = 4; unsigned data = 0;
        for (unsigned d = 0; d < 4096 && best; d++) { const int e = popcount32(miWord(d) ^ rx); if (e < best) { best = e; data = d; } }
        if (best > 3) return -1;
        total += best;
        out = out << 12 | data;
    }
    mi = (uint32_t)(out >> 4);
    return (out & 15) == miCrc4(mi) ? total : -1;
}

// Burst F (single burst embedded signalling, ETSI TS 102 361-1 B.2.2): 11 bits in a Hamming (16,11) row and its copy, interleaved by 17 mod 32.
// The low three bits are the algorithm (1 = RC4), the eight above them the key number.
inline void encIdEncode(int alg, int key, Bits& out32) {
    const unsigned info = ((unsigned)key & 0xFF) << 3 | ((unsigned)alg & 7);
    const unsigned w = info << 5 | hammingParity(kHam16114, info);
    out32.assign(32, 0);
    for (int i = 0; i < 32; i++) out32[(size_t)(i * 17 % 32)] = (uint8_t)(w >> (15 - i % 16) & 1);
}
inline bool encIdDecode(const Bits& in32, int& alg, int& key) {
    if (in32.size() < 32) return false;
    unsigned row[2] = {0, 0};
    for (int i = 0; i < 32; i++) row[i / 16] = row[i / 16] << 1 | (in32[(size_t)(i * 17 % 32)] & 1u);
    if (popcount32(row[0] ^ row[1]) > 2 || hammingCorrect(kHam16114, row[0]) < 0 || hammingCorrect(kHam16114, row[1]) < 0 || row[0] != row[1]) return false;
    alg = (int)(row[0] >> 5 & 7); key = (int)(row[0] >> 8 & 0xFF);
    return alg != 0;
}

} // namespace dmr
} // namespace dect2
