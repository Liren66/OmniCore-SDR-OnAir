// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mobitex frame hunter over hard bits (from any GMSK demodulator, 8000 bit/s).
//
// Frame as the hunter reads it, bit by bit after the bit-sync preamble:
//   sync word      16 bits   learned: a word that follows a preamble in kLearnFrames good frames becomes a sync
//   header         36 bits   three Hamming(12,8) words: base id, control, block count (1..32)
//   blocks         240 bits each: 18 data bytes + CRC-16 X.25 (big endian), Hamming(12,8) per byte pair,
//                  block-interleaved (mobitex::interleaveIndex)
// A preamble is at least 16 alternating bits right before the sync word.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <vector>

namespace dect2::mobitex {

struct MobitexFrame {
    uint16_t sync = 0;
    uint8_t base = 0;
    uint8_t control = 0;
    int blocks = 0;
    int crcOk = 0;                  // blocks whose CRC-16 checked out
    std::vector<uint8_t> data;      // 18 bytes per block, in block order (a block with a bad CRC is as decoded)
};

class MobitexRx {
public:
    using Callback = std::function<void(const MobitexFrame&)>;
    static constexpr int kLearnFrames = 3;

    // knownSyncs: syncs to report from the start (in addition to the learned ones)
    explicit MobitexRx(Callback cb, std::vector<uint16_t> knownSyncs = {});

    // one hard bit (0 or 1); every frame with at least one good block is passed to the callback
    void pushBit(uint8_t bit) { pushSoft(bit ? 1.f : -1.f); }
    // one symbol as the discriminator gives it: each frame is cut at the mean of its own preamble, so a carrier offset does not matter
    void pushSoft(float v);
    void addSync(uint16_t sync);
    std::vector<uint16_t> syncs() const;

private:
    struct Cand {
        uint64_t start = 0;         // absolute bit index of the first header bit
        uint16_t sync = 0;
        float level = 0;            // the mean of the preamble: a symbol above it is a 1
        int blocks = -1;            // known once the header decoded
        uint8_t base = 0, control = 0;
    };
    bool advance(Cand& c);         // true when the candidate is finished (done or rejected)
    bool decodeBlock(uint64_t first, float level, uint8_t* out18) const;
    uint8_t bitAt(uint64_t abs, float level) const { return buf_[(size_t)(abs - base_)] > level ? 1 : 0; }

    Callback cb_;
    float last_[32] = {};           // the newest 32 symbols, symbol k of the stream at k % 32
    uint64_t total_ = 0;            // symbols pushed so far
    uint64_t base_ = 0;             // absolute index of buf_[0]
    std::vector<float> buf_;        // recent symbols, trimmed to what the pending candidates still need
    std::vector<Cand> cands_;
    std::vector<uint16_t> syncs_;
    std::map<uint16_t, int> votes_;
};

} // namespace dect2::mobitex
