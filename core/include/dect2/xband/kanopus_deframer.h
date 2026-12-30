// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Kanopus-V: the differential QPSK decoder, the 3072-byte outer frame and the PMSS frames inside it. The bits stay packed: the sync words
// are looked for at 64 places at once, and an outer frame is taken apart 64 bits at a time.
//
// Frame layout from SatDump's pipelines and plugins (GPL-3.0, Copyright Aang23 and contributors), written for OnAir; see THIRD_PARTY.md.
#pragma once
#include "dect2/common/bits.h"
#include <algorithm>
#include <bit>
#include <cstdint>
#include <functional>
#include <iterator>

namespace dect2::xband {

class KanopusDeframer {
public:
    static constexpr int kPmssBytes = 1960;
    std::function<void(uint8_t*)> onFrame;   // a PMSS frame of kPmssBytes; the callee may change the bytes
    bool locked() const { return locked_; }

    // The differential decoder, and what is left in the PMSS sync register, go on over a reset
    void reset() {
        std::fill(std::begin(ring_), std::end(ring_), 0);
        have_ = at_ = kBits; skip_ = bad_ = 0; locked_ = false; pmssIn_ = 0; pmssSync_ = false; accN_ = 0;
    }
    // One QPSK symbol, x and y: its two rails are not negative. The symbols are worked on in groups: flush() after the last one of a block.
    void symbol(bool x, bool y) {
        acc_ = acc_ << 2 | (uint64_t)x << 1 | (uint64_t)y;
        if (++accN_ == 32) flush();
    }
    void flush() {
        int n = accN_;
        accN_ = 0;
        if (n == 0) return;
        const uint64_t w = acc_;
        constexpr uint64_t kLow = 0x5555555555555555ull;
        const uint64_t before = n == 32 ? prev_ << 62 : prev_ << (2 * n - 2);
        const uint64_t d = w ^ ((n == 32 ? w : w & ((1ull << 2 * n) - 1)) >> 2 | before);
        const uint64_t odd = (w ^ w >> 1) & kLow, swap = odd | odd << 1;   // where the rails differ the two bits change places
        const uint64_t out = ((d & ~swap) | (((d >> 1 & kLow) | (d & kLow) << 1) & swap)) ^ kLow;
        prev_ = w & 3;
        if (!havePrev_) { havePrev_ = true; n--; }   // the very first symbol is only a reference
        if (n > 0) { put(n == 32 ? out : out & ((1ull << 2 * n) - 1), 2 * n); search(); }
    }

private:
    static constexpr int kBits = 3072 * 8, kWords = 512;   // the ring holds a frame, the bits of a group and room to spare
    static constexpr uint8_t kSync[4] = {0b00000100, 0b10110011, 0b11100011, 0b01110101};   // at the start of the first four eighths, in the first two of eight interleaved streams
    uint64_t ring_[kWords] = {};
    uint64_t have_ = kBits, at_ = kBits;   // bits written, bits looked at (counted from a frame of zeros before the first one)
    uint64_t acc_ = 0, prev_ = 0;
    int accN_ = 0, skip_ = 0, bad_ = 0;
    bool havePrev_ = false, locked_ = false;
    uint8_t pmss_[kPmssBytes] = {};
    int pmssIn_ = 0, pmssSkip_ = 0;        // bytes the frame still wants, bytes before the next sync word is looked for
    uint64_t srHi_ = 0, srLo_ = 0;         // the last 16 bytes
    bool pmssSync_ = false;

    // n bits, the first one highest, zeros above them
    void put(uint64_t v, int n) {
        const size_t i = (size_t)(have_ >> 6) % kWords;
        const int off = (int)(have_ & 63);
        const uint64_t top = v << (64 - n);
        if (off == 0) ring_[i] = top;
        else {
            ring_[i] = (ring_[i] & ~(~0ull >> off)) | top >> off;
            if (off + n > 64) ring_[(i + 1) % kWords] = top << (64 - off);
        }
        have_ += (uint64_t)n;
    }
    uint64_t load(uint64_t bit) const {
        const size_t i = (size_t)(bit >> 6) % kWords;
        const int off = (int)(bit & 63);
        return off == 0 ? ring_[i] : ring_[i] << off | ring_[(i + 1) % kWords] >> (64 - off);
    }
    // The places among the 64 from `first` on where all sync bits are right, the first place highest
    uint64_t exact(uint64_t first) const {
        uint64_t m = ~0ull;
        for (int s = 0; s < 4; s++) for (int k = 0; k < 8; k++) for (int f = 0; f < 2; f++) {
            const uint64_t v = load(first + (uint64_t)(s * kBits / 8 + k * 8 + f));
            m &= kSync[s] >> (7 - k) & 1 ? v : ~v;
            if (m == 0) return 0;
        }
        return m;
    }
    int wrongBits(uint64_t first) const {
        int e = 0;
        for (int s = 0; s < 4; s++) {
            uint64_t want = 0;
            for (int k = 0; k < 8; k++) want = want << 8 | (kSync[s] >> (7 - k) & 1 ? 0xC0u : 0u);
            e += bits::popcount((uint64_t)((load(first + (uint64_t)(s * kBits / 8)) ^ want) & 0xC0C0C0C0C0C0C0C0ull));
        }
        return e;
    }
    void search() {
        while (at_ < have_) {
            const int left = (int)(have_ - at_);
            if (skip_ > 0) { const int k = std::min(skip_, left); skip_ -= k; at_ += (uint64_t)k; continue; }
            const uint64_t first = at_ - (kBits - 1);   // of the frame that ends with the bit at at_
            if (!locked_) {
                const uint64_t m = exact(first);
                const int k = m ? std::countl_zero(m) : 64;
                if (k >= std::min(left, 64)) { at_ += (uint64_t)std::min(left, 64); continue; }
                at_ += (uint64_t)k;
                take(first + (uint64_t)k);
            } else if (wrongBits(first) < 10) take(first);
            else { at_++; if (++bad_ > 10) locked_ = false; }
        }
    }
    static uint64_t transpose8(uint64_t x) {   // 8 x 8 bits, a row a byte
        uint64_t t = (x ^ x >> 7) & 0x00AA00AA00AA00AAull; x ^= t ^ t << 7;
        t = (x ^ x >> 14) & 0x0000CCCC0000CCCCull; x ^= t ^ t << 14;
        t = (x ^ x >> 28) & 0x00000000F0F0F0F0ull; return x ^ t ^ t << 28;
    }
    void take(uint64_t first) {
        static constexpr uint8_t kMask[48] = {0x55,0xE2,0xA4,0x6A,0x30,0xA7,0xDA,0x16,0x24,0x86,0x39,0x07,0x0D,0x1D,0xEC,0x64,0xF0,0x3D,0xD7,0x66,0x98,0x08,0x15,0x94,0xA0,0xBA,0x5B,0x22,0x3E,0x67,0x40,0x1B,0x54,0x3A,0xB7,0x2B,0x9E,0xB0,0x4B,0xD3,0xB6,0xF3,0x8D,0xF1,0xE5,0xC4,0x27,0x36};
        locked_ = true; bad_ = 0; at_++; skip_ = kBits - 1;
        uint8_t out[kBits / 8 - 16];   // without the sync words
        int y = 0;
        for (int i = 0; i < kBits / 64; i++) {
            const uint64_t v = transpose8(load(first + (uint64_t)(64 * i))) ^ kMask[i % 48] * 0x0101010101010101ull;
            for (int f = i % 48 == 0 ? 2 : 0; f < 8; f++) out[y++] = (uint8_t)(v >> (56 - 8 * (f ^ 1)));   // each pair of streams the other way round
        }
        pmssBytes(out, y);
    }
    void shiftIn(uint8_t b) { srHi_ = srHi_ << 8 | srLo_ >> 56; srLo_ = srLo_ << 8 | b; }
    void pmssBytes(const uint8_t* p, int n) {
        while (n > 0) {
            if (pmssIn_ > 0) {
                const int k = std::min(n, pmssIn_);
                std::copy(p, p + k, pmss_ + kPmssBytes - pmssIn_);
                for (int i = std::max(0, k - 16); i < k; i++) shiftIn(p[i]);
                p += k; n -= k; pmssIn_ -= k;
                if (pmssIn_ == 0 && onFrame) onFrame(pmss_);
                continue;
            }
            shiftIn(*p++); n--;
            if (pmssSkip_ > 0) { pmssSkip_--; continue; }
            constexpr uint64_t kWord = 0xF50AF50AF50AF50Aull;
            const int e = bits::popcount(srHi_ ^ kWord) + bits::popcount(srLo_ ^ kWord);
            if (pmssSync_ ? e >= 8 : e != 0) { pmssSync_ = false; continue; }
            pmssIn_ = kPmssBytes - 16; pmssSkip_ = 15;
            for (int i = 0; i < 8; i++) { pmss_[i] = (uint8_t)(srHi_ >> (56 - 8 * i)); pmss_[8 + i] = (uint8_t)(srLo_ >> (56 - 8 * i)); }
            if (e == 0) pmssSync_ = true;
        }
    }
};

} // namespace dect2::xband
