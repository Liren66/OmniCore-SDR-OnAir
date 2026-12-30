// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T2 / DVB-S2 style IRA LDPC codes defined by 360-bit-group address tables.
#pragma once
#include <cstdint>
#include <vector>

namespace dect2 {

class LdpcCode {
public:
    // `rows[r]` lists the parity-check addresses of the 360 information bits of group r (value 0 terminated by `len`).
    LdpcCode(int k, int n, const std::vector<std::vector<int>>& rows);
    int k() const { return k_; }
    int n() const { return n_; }

    // Systematic encode: bits[0..k) in, bits[k..n) out.
    void encode(std::vector<uint8_t>& bits) const;

    // Normalised min-sum decoding. llr > 0 means bit 0. Returns true if all parity checks are satisfied.
    // hard[0..n) receives the decided bits. `iters` gets the iteration count used.
    bool decode(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters = nullptr) const;
    // Layered sum-product (belief propagation, tanh rule) on the same conventions: about 0.5-1 dB better than min-sum on a heavily
    // punctured and shortened code (DVB-T2 L1-pre / L1-post, where many bits enter with no information), and much slower. For single
    // signalling blocks, not for the data.
    bool decodeBp(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters = nullptr) const;

    // Quasi-cyclic layer structure (used by the GPU decoder): layer r lists (group, shift) of the information columns.
    struct Conn { int group, shift; };
    const std::vector<std::vector<Conn>>& layers() const { return layers_; }
    int q() const { return q_; }
    const std::vector<int>& chkStart() const { return chkStart_; }   // check -> variable adjacency (for reference decoders in the benchmarks)
    const std::vector<int>& chkVar() const { return chkVar_; }
    int groups() const { return groups_; }

    // Fast layered normalised min-sum exploiting the quasi-cyclic (360) structure; same interface and conventions. `boxCorr`: the edges that do
    // not hold the smallest input get the box-plus of the two smallest (scaled by alpha) instead of the smallest alone; closer to belief
    // propagation (0.1 to 0.2 dB on the DVB-S2 codes) but it needs LLRs in their true scale (log likelihood ratios, not just signs and ratios).
    bool decodeFast(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters = nullptr, float alpha = 0.78f, bool boxCorr = false) const;

    // Same layered schedule as decodeFast on saturating 8-bit values (16 or 32 checks per vector instead of 4 or 8). The LLRs are scaled to the 8-bit
    // range from their own mean (about 16); the normalisation is `alpha` rounded to 1/32 (0.5 .. 26/32). A frame it does not decode but nearly does (few
    // unsatisfied checks) goes on to decodeFast with the same alpha; a damaged frame (a gap in the samples) does not, that would cost more than the
    // frame is worth.
    bool decodeFast8(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters = nullptr, float alpha = 0.8125f, bool boxCorr = false, bool floatFallback = true) const;

    // The parity checks on signs alone, 64 to a word: the first layer (of q) with a check that fails, -1 when `llr` (n values) is a code word as it is.
    // A few microseconds for a DVB-S2 frame. Codes that do not consist of 360-groups: always 0.
    int failedLayer(const float* llr) const;
    // The same on packed bits (bit i of a 360-group: word i / 64, bit i % 64). inf: 13 words per information group, its 360 bits twice in a row
    // (ldpcDouble360); par: 6 words per layer r, bit m = parity bit r + q m.
    int failedLayerPacked(const uint64_t* inf, const uint64_t* par) const;
private:
    bool decodeQ8Body(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, int* unsat, bool boxCorr) const;
    bool decodeQ8Avx2(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, int* unsat, bool boxCorr) const;
    // decodeFast compiled for the baseline and for AVX2 + FMA (picked at run time, dect2/dsp/simd.h)
    bool decodeFastBody(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, bool boxCorr) const;
    bool decodeFastAvx2(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, bool boxCorr) const;
    int k_, n_, m_;
    // check -> variable adjacency (CSR)
    std::vector<int> chkStart_, chkVar_;
    // quasi-cyclic layer structure: layer r lists (group, shift) of the information columns that reach it
    std::vector<std::vector<Conn>> layers_;
    int q_ = 0, groups_ = 0;
    // information-bit edges for encoding: parity index p, info index d
    std::vector<int> encP_, encD_;
};


// 360 bits (6 words, the rest zero) -> the same bits twice in a row (13 words, the last one zero)
inline void ldpcDouble360(const uint64_t w[6], uint64_t out[13]) {
    for (int i = 0; i < 5; i++) out[i] = w[i];
    out[5] = w[5] | w[0] << 40;
    for (int i = 0; i < 6; i++) out[6 + i] = w[i] >> 24 | (i < 5 ? w[i + 1] << 40 : 0);
    out[12] = 0;
}

} // namespace dect2
