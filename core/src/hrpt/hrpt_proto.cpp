// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HRPT / AHRPT layers above the demodulator (see hrpt_proto.h).
#include "dect2/hrpt/hrpt_proto.h"
#include "dect2/dsp/viterbi27_step.h"
#include <cstring>
#include "dect2/common/bits.h"

namespace dect2::hrpt {

const uint16_t kNoaaSync[kNoaaSyncWords] = {0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095};

namespace {
inline int parity7(unsigned v) { return dect2::bits::parity(v & 0xFFu); }   // folds the low 8 bits, as before
}

void CcsdsEncoder::push(int bit, uint8_t& a, uint8_t& b) {
    sr = (uint8_t)(((sr << 1) | (bit & 1)) & 0x7F);
    a = (uint8_t)parity7(sr & 0x4F);          // G1 = 171 octal, newest bit at the least significant end
    b = (uint8_t)(parity7(sr & 0x6D) ^ 1);    // G2 = 133 octal, inverted
}

int Puncture34::push(int bit, uint8_t* out) {
    sr = (uint8_t)(((sr << 1) | (bit & 1)) & 0x7F);
    const uint8_t c1 = (uint8_t)parity7(sr & 0x4F), c2 = (uint8_t)parity7(sr & 0x6D);
    const int k = at;
    at = (at + 1) % 3;
    if (k == 0) { out[0] = c1; out[1] = c2; return 2; }
    out[0] = k == 1 ? c2 : c1;
    return 1;
}

void packWords(const uint16_t* w, size_t n, uint8_t* out) {
    for (size_t i = 0; i < n; i++)
        for (int k = 9; k >= 0; k--) {
            const size_t bit = i * 10 + (size_t)(9 - k);
            if (w[i] >> k & 1) out[bit >> 3] = (uint8_t)(out[bit >> 3] | 0x80 >> (bit & 7));
        }
}

void unpackWords(const uint8_t* in, size_t n, uint16_t* w) {
    for (size_t i = 0; i < n; i++) {
        unsigned v = 0;
        for (int k = 0; k < 10; k++) {
            const size_t bit = i * 10 + (size_t)k;
            v = v << 1 | (unsigned)(in[bit >> 3] >> (7 - (bit & 7)) & 1);
        }
        w[i] = (uint16_t)v;
    }
}

bool decodeAvhrrPacket(const std::vector<uint8_t>& u, Line& out) {
    if ((int)u.size() < kAvhrrUserBytes) return false;
    out.day = (uint32_t)(u[0] << 8 | u[1]);
    out.ms = (uint32_t)u[2] << 24 | (uint32_t)u[3] << 16 | (uint32_t)u[4] << 8 | u[5];
    const size_t nw = (size_t)(kAvhrrUserBytes - kAvhrrDataByte) * 8 / 10;
    std::vector<uint16_t> w(nw);
    unpackWords(&u[kAvhrrDataByte], nw, w.data());
    for (int x = 0; x < kHrptWidth; x++)
        for (int c = 0; c < kHrptChannels; c++) out.px[(size_t)c * kHrptWidth + (size_t)x] = w[(size_t)(kAvhrrFirstWord + x * kHrptChannels + c)];
    return true;
}

std::vector<uint8_t> encodeAvhrrPacket(const Line& l) {
    std::vector<uint8_t> u(kAvhrrUserBytes, 0);
    u[0] = (uint8_t)(l.day >> 8); u[1] = (uint8_t)l.day;
    u[2] = (uint8_t)(l.ms >> 24); u[3] = (uint8_t)(l.ms >> 16); u[4] = (uint8_t)(l.ms >> 8); u[5] = (uint8_t)l.ms;
    const size_t nw = (size_t)(kAvhrrUserBytes - kAvhrrDataByte) * 8 / 10;
    std::vector<uint16_t> w(nw, 0);
    for (int x = 0; x < kHrptWidth; x++)
        for (int c = 0; c < kHrptChannels; c++) w[(size_t)(kAvhrrFirstWord + x * kHrptChannels + c)] = l.px[(size_t)c * kHrptWidth + (size_t)x] & 0x3FF;
    packWords(w.data(), nw, &u[kAvhrrDataByte]);
    return u;
}

uint64_t noaaSync60() {
    uint64_t v = 0;
    for (int i = 0; i < kNoaaSyncWords; i++) v = v << 10 | kNoaaSync[i];
    return v;
}

bool decodeNoaaFrame(const uint16_t w[kNoaaWords], Line& out) {
    int err = 0;
    for (int i = 0; i < kNoaaSyncWords; i++) err += ::dect2::bits::popcount((uint32_t)((unsigned)(w[i] ^ kNoaaSync[i]) & 0x3FF));
    if (err > 12) return false;
    out.day = (uint32_t)(w[8] >> 1 & 0x1FF);
    out.ms = (uint32_t)(w[9] & 0x7F) << 20 | (uint32_t)(w[10] & 0x3FF) << 10 | (uint32_t)(w[11] & 0x3FF);
    for (int x = 0; x < kHrptWidth; x++)
        for (int c = 0; c < kHrptChannels; c++) out.px[(size_t)c * kHrptWidth + (size_t)x] = w[kNoaaImageWord + x * kHrptChannels + c] & 0x3FF;
    return true;
}

void encodeNoaaFrame(const Line& l, uint16_t w[kNoaaWords]) {
    std::memset(w, 0, sizeof(uint16_t) * kNoaaWords);
    for (int i = 0; i < kNoaaSyncWords; i++) w[i] = kNoaaSync[i];
    w[8] = (uint16_t)((l.day & 0x1FF) << 1);
    w[9] = (uint16_t)(l.ms >> 20 & 0x7F);
    w[10] = (uint16_t)(l.ms >> 10 & 0x3FF);
    w[11] = (uint16_t)(l.ms & 0x3FF);
    for (int x = 0; x < kHrptWidth; x++)
        for (int c = 0; c < kHrptChannels; c++) w[kNoaaImageWord + x * kHrptChannels + c] = l.px[(size_t)c * kHrptWidth + (size_t)x] & 0x3FF;
}

// --- Viterbi ---------------------------------------------------------------------------------------------------------------------
namespace {
constexpr int kTb = 96, kEmit = 64;
}

void Viterbi::reset() { for (auto& v : m_) v = 0; n_ = 0; traced_ = 0; sinceNorm_ = 0; out_.clear(); }

void Viterbi::push(int a, int b) {
    vit27::step(vit27::signs(), m_, dec_[n_++], a, b);
    if (++sinceNorm_ >= 32) {   // 32 steps grow a metric by at most 32 x 254
        sinceNorm_ = 0;
        const int16_t base = m_[0];
        for (int s = 0; s < 64; s++) m_[s] = (int16_t)(m_[s] - base);
    }
    if (n_ >= kTb + kEmit) traceback(kEmit, false);
}

void Viterbi::traceback(int emit, bool all) {
    int s = 0;
    for (int i = 1; i < 64; i++) if (m_[i] > m_[s]) s = i;
    // back to where this path meets the one of the last traceback: from there on the two are the same
    for (int t = n_ - 1; t >= 0; t--) {
        if (t < traced_ && path_[t] == s) break;
        path_[t] = (uint8_t)s;
        s = vit27::previous(dec_[t], s);
    }
    const int k = all ? n_ : emit;
    for (int t = 0; t < k; t++) out_.push_back((uint8_t)(path_[t] & 1));
    traced_ = n_ - k;
    std::memmove(path_, path_ + k, (size_t)traced_);
    std::memmove(dec_, dec_[k], (size_t)traced_ * sizeof dec_[0]);
    n_ -= k;
}

void Viterbi::flush() { if (n_ > 0) traceback(0, true); }

} // namespace dect2::hrpt
