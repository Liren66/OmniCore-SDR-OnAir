// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/simd.h"
#include "dect2/atsc/atsc.h"
#include "dect2/fec/fec_proto.h"
#include "dect2/common/stage_prof.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace atsc {

const uint8_t kPn511[511] = {
    0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 0,
    0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1,
    0, 1, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1, 0, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 1, 0, 1, 0,
    0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 1, 1, 1,
    1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1,
    0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0,
    1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0,
    0, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0,
    0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1,
    0, 0, 0, 1, 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 0, 1, 1, 1, 0, 1, 1, 0, 1,
    1, 0, 0, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 1,
    1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 0, 0, 1, 1, 0, 1,
    1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0,
    1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0,
    1, 1, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0, 1, 1, 0, 1,
    0, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
};
const uint8_t kPn63[63] = {
    1, 1, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1,
    1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 0, 0,
};

void fieldSyncSymbols(bool field2, const uint8_t prev12[12], uint8_t* p) {
    static const uint8_t bin[2] = {1, 6};   // binary value -> symbol (-5 / +5)
    int i = 0;
    p[i++] = bin[1]; p[i++] = bin[0]; p[i++] = bin[0]; p[i++] = bin[1];   // segment sync
    for (int j = 0; j < 511; j++) p[i++] = bin[kPn511[j]];
    for (int j = 0; j < 63; j++) p[i++] = bin[kPn63[j]];
    for (int j = 0; j < 63; j++) p[i++] = bin[kPn63[j] ^ (field2 ? 1 : 0)];
    for (int j = 0; j < 63; j++) p[i++] = bin[kPn63[j]];
    // 24 bits of VSB mode identification (8-VSB): 0000 1010 0101 1111 0101 1010
    static const uint8_t mode[24] = {0,0,0,0, 1,0,1,0, 0,1,0,1, 1,1,1,1, 0,1,0,1, 1,0,1,0};
    for (int j = 0; j < 24; j++) p[i++] = bin[mode[j]];
    for (int j = 0; j < 92; j++) p[i++] = bin[kPn63[j % 63]];                // reserved
    for (int j = 0; j < 12; j++) p[i++] = prev12[j];                          // pre-code
}

// ---------------------------------------------------------------- randomiser
void Randomizer::apply(uint8_t* data, size_t n) {
    for (size_t k = 0; k < n; k++) {
        const unsigned st = state_;
        unsigned o = 0;
        if (st & 0x8000) o |= 0x01;
        if (st & 0x2000) o |= 0x02;
        if (st & 0x1000) o |= 0x04;
        if (st & 0x0200) o |= 0x08;
        if (st & 0x0020) o |= 0x10;
        if (st & 0x0010) o |= 0x20;
        if (st & 0x0008) o |= 0x40;
        if (st & 0x0004) o |= 0x80;
        data[k] ^= (uint8_t)o;
        state_ = (st & 1) ? (((st ^ 0xa638u) >> 1) | 0x8000u) : (st >> 1);
    }
}

// ---------------------------------------------------------------- Reed-Solomon (207,187): core/src/fec/fec_proto.cpp (C++) or the Rust crate onair_fec
void rsEncode(const uint8_t* in, uint8_t* out) { fecp::rs207Encode(in, out); }
int rsDecode(uint8_t* r) { return fecp::rs207Decode(r); }

// ---------------------------------------------------------------- byte interleaver
ByteInterleaver::ByteInterleaver(bool inverse) : inverse_(inverse) {
    fifo_.resize(kInterleave);
    for (int c = 0; c < kInterleave; c++) fifo_[c].v.assign(inverse ? (kInterleave - 1 - c) * 4 : c * 4, 0);
    if (inverse) align_.v.assign(156, 0);
}

void ByteInterleaver::reset() {
    comm_ = 0;
    for (auto& f : fifo_) { std::fill(f.v.begin(), f.v.end(), 0); f.pos = 0; }
    std::fill(align_.v.begin(), align_.v.end(), 0); align_.pos = 0;
}

void ByteInterleaver::process(const uint8_t* in, uint8_t* out, size_t n) {
    for (size_t i = 0; i < n; i++) {
        uint8_t b = fifo_[comm_].stuff(in[i]);
        if (++comm_ >= kInterleave) comm_ = 0;
        out[i] = inverse_ ? align_.stuff(b) : b;
    }
}

// ---------------------------------------------------------------- trellis
const TrellisTables& trellis() {
    static const TrellisTables t = {
        {0, 1, 4, 5, 2, 3, 6, 7, 1, 0, 5, 4, 3, 2, 7, 6, 4, 5, 0, 1, 6, 7, 2, 3, 5, 4, 1, 0, 7, 6, 3, 2},
        {0, 2, 4, 6, 1, 3, 5, 7, 0, 2, 4, 6, 1, 3, 5, 7, 4, 6, 0, 2, 5, 7, 1, 3, 4, 6, 0, 2, 5, 7, 1, 3}};
    return t;
}

const TrellisMap& trellisMap() {
    static const TrellisMap m = [] {
        TrellisMap t;
        const int IN = 12 * kSegBytes;
        int encoder = kNumEnc - 4, skip = 0, outpos = 0, nextSeg = 0;
        int bufByte[kNumEnc] = {};
        int cnt[kNumEnc] = {};
        for (int chunk = 0; chunk < IN; chunk += kNumEnc) {
            if (outpos >= nextSeg) { encoder = (encoder + 4) % kNumEnc; skip = 1; }
            for (int i = 0; i < kNumEnc; i++) { bufByte[encoder] = chunk + i; encoder = (encoder + 1) % kNumEnc; }
            for (int shift = 6; shift >= 0; shift -= 2) {
                if (outpos >= nextSeg) {
                    outpos += 4;
                    nextSeg = outpos + 828;
                    if (!skip) encoder = (encoder + 4) % kNumEnc;
                    skip = 0;
                }
                for (int i = 0; i < kNumEnc; i++) {
                    const int k = cnt[encoder]++;
                    t.symPos[encoder][k] = outpos;
                    t.byteIdx[encoder][k] = bufByte[encoder];
                    t.shift[encoder][k] = shift;
                    outpos++;
                    encoder = (encoder + 1) % kNumEnc;
                }
            }
        }
        return t;
    }();
    return m;
}

// ---------------------------------------------------------------- field encoder
FieldEncoder::FieldEncoder() {
    memset(encState_, 0, sizeof encState_);
    memset(last12_, 0, sizeof last12_);
}

void FieldEncoder::encode(const uint8_t* ts, bool field2, uint8_t* symbols) {
    Randomizer rnd;
    std::vector<uint8_t> rs(kDataSegs * kSegBytes), il(kDataSegs * kSegBytes);
    for (int p = 0; p < kDataSegs; p++) {
        uint8_t m[187];
        memcpy(m, ts + p * kTsBytes + 1, 187);
        rnd.apply(m, 187);
        rsEncode(m, &rs[p * kSegBytes]);
    }
    il_.syncCommutator();
    il_.process(rs.data(), il.data(), il.size());
    fieldSyncSymbols(field2, last12_, symbols);
    const TrellisTables& tt = trellis();
    const TrellisMap& tm = trellisMap();
    for (int blk = 0; blk < kDataSegs / 12; blk++) {
        uint8_t* out = symbols + (size_t)(1 + blk * 12) * kSegSyms;
        for (int s = 0; s < 12; s++) { uint8_t* g = out + s * kSegSyms; g[0] = 6; g[1] = 1; g[2] = 1; g[3] = 6; }
        const uint8_t* in = &il[(size_t)blk * 12 * kSegBytes];
        for (int e = 0; e < kNumEnc; e++) {
            uint8_t st = encState_[e];
            for (int k = 0; k < 828; k++) {
                const int dibit = (in[tm.byteIdx[e][k]] >> tm.shift[e][k]) & 3;
                const int idx = (st << 2) + dibit;
                st = tt.next[idx];
                out[tm.symPos[e][k]] = tt.out[idx];
            }
            encState_[e] = st;
        }
    }
    memcpy(last12_, symbols + (size_t)(kFieldSegs - 1) * kSegSyms + kSegSyms - 12, 12);
}

// ---------------------------------------------------------------- field decoder
FieldDecoder::FieldDecoder() { reset(); }

void FieldDecoder::reset() {
    dil_.reset();
    rnd_.reset();
    warm_ = kDelaySegs;
}

namespace {
// The twelve trellis encoders of a field are decoded side by side: every step is the same for all of them.
// The eight states are a four-state code (the pair Z1 Z0 of a symbol comes from it) and the last bit of the precoder, which is Z2 of the symbol before.
// Z2 is free in every state, so the best path is found over the four states alone, each branch taking the better of its two levels (they lie eight
// apart); the precoder is undone on the path. The path is the one a search over all eight states finds, for a quarter of the work.
//   state 0 <- 0 with pair 0 or 2 with pair 2;  1 <- 0 with 2 or 2 with 0;  2 <- 1 with 1 or 3 with 3;  3 <- 1 with 3 or 3 with 1
constexpr int kLanes = kNumEnc;
constexpr uint8_t kFrom[4][2] = {{0, 2}, {0, 2}, {1, 3}, {1, 3}}, kPair[4][2] = {{0, 2}, {2, 0}, {1, 3}, {3, 1}};
// kBack[state << 8 | decisions of a step]: the symbol << 2 | the state before
struct BackTab {
    uint8_t v[1024] = {};
    constexpr BackTab() {
        for (int s = 0; s < 4; s++) for (int d = 0; d < 256; d++) {
            const int j = d >> (4 + s) & 1, q = kPair[s][j];
            v[s << 8 | d] = (uint8_t)(((d >> q & 1) * 4 + q) << 2 | kFrom[s][j]);
        }
    }
};
constexpr BackTab kBack;

// xt[t * kLanes + l]: the level of encoder l at step t, n a multiple of 4. dec[t / 4 * kLanes + l]: the decisions of four steps, a byte each, the first
// in the highest: bits 0-3 Z2 for each pair, bits 4-7 which way into each state. fin[l]: the best state at the end.
#if defined(__GNUC__) && !defined(DECT2_NO_SIMD)
static_assert(kLanes == 12, "three vectors of four lanes");
DECT2_SIMD_BODY void viterbiLanesBody(const float* xt, int n, uint32_t* dec, int* fin) {
    typedef float v4 __attribute__((vector_size(16)));
    typedef int32_t i4 __attribute__((vector_size(16)));
    alignas(16) float end[4][kLanes];
    for (int v = 0; v < kLanes; v += 4) {   // one vector of encoders after the other: everything stays in registers
        v4 p0 = {}, p1 = {}, p2 = {}, p3 = {};
        for (int t = 0; t < n; t += 4) {
            i4 bits = {};
            for (int k = 0; k < 4; k++) {
                v4 x;
                std::memcpy(&x, xt + (size_t)(t + k) * kLanes + v, sizeof x);
                const i4 z0 = x > -3.f, z1 = x > -1.f, z2 = x > 1.f, z3 = x > 3.f;
                const v4 e0 = z0 ? x - 1.f : x + 7.f, e1 = z1 ? x - 3.f : x + 5.f, e2 = z2 ? x - 5.f : x + 3.f, e3 = z3 ? x - 7.f : x + 1.f;
                const v4 d0 = e0 * e0, d1 = e1 * e1, d2 = e2 * e2, d3 = e3 * e3;
                const v4 a0 = p0 + d0, b0 = p2 + d2, a1 = p0 + d2, b1 = p2 + d0, a2 = p1 + d1, b2 = p3 + d3, a3 = p1 + d3, b3 = p3 + d1;
                const i4 w0 = b0 < a0, w1 = b1 < a1, w2 = b2 < a2, w3 = b3 < a3;
                const v4 n0 = b0 < a0 ? b0 : a0, n1 = b1 < a1 ? b1 : a1, n2 = b2 < a2 ? b2 : a2, n3 = b3 < a3 ? b3 : a3;
                p0 = n0; p1 = n1; p2 = n2; p3 = n3;
                bits = (bits << 8) | (((z0 & 1) | (z1 & 2)) | ((z2 & 4) | (z3 & 8))) | (((w0 & 16) | (w1 & 32)) | ((w2 & 64) | (w3 & 128)));
            }
            const v4 m0 = p1 < p0 ? p1 : p0, m1 = p3 < p2 ? p3 : p2, low = m1 < m0 ? m1 : m0;   // once in four steps: it is in the chain from step to step
            p0 -= low; p1 -= low; p2 -= low; p3 -= low;
            std::memcpy(dec + (size_t)(t / 4) * kLanes + v, &bits, sizeof bits);
        }
        std::memcpy(&end[0][v], &p0, 16); std::memcpy(&end[1][v], &p1, 16); std::memcpy(&end[2][v], &p2, 16); std::memcpy(&end[3][v], &p3, 16);
    }
    for (int l = 0; l < kLanes; l++) {
        fin[l] = 0;
        for (int s = 1; s < 4; s++) if (end[s][l] < end[fin[l]][l]) fin[l] = s;
    }
}
DECT2_AVX2_DISPATCH(void, viterbiLanes, (const float* xt, int n, uint32_t* dec, int* fin), (xt, n, dec, fin))
#else
void viterbiLanes(const float* xt, int n, uint32_t* dec, int* fin) {
    for (int l = 0; l < kLanes; l++) {
        float p[4] = {};
        for (int t = 0; t < n; t++) {
            const float x = xt[(size_t)t * kLanes + l];
            float d[4], m[4];
            uint32_t bits = 0;
            for (int q = 0; q < 4; q++) { const bool z = x > (float)(2 * q - 3); const float e = x - (float)(z ? 2 * q + 1 : 2 * q - 7); d[q] = e * e; bits |= (uint32_t)z << q; }
            for (int s = 0; s < 4; s++) {
                const float a = p[kFrom[s][0]] + d[kPair[s][0]], b = p[kFrom[s][1]] + d[kPair[s][1]];
                m[s] = b < a ? b : a; bits |= (uint32_t)(b < a) << (4 + s);
            }
            const float low = (t & 3) == 3 ? std::min(std::min(m[0], m[1]), std::min(m[2], m[3])) : 0.f;
            for (int s = 0; s < 4; s++) p[s] = m[s] - low;
            uint32_t& w = dec[(size_t)(t / 4) * kLanes + l];
            w = w << 8 | bits;
        }
        fin[l] = 0;
        for (int s = 1; s < 4; s++) if (p[s] < p[fin[l]]) fin[l] = s;
    }
}
#endif
}

int FieldDecoder::decode(const float* levels, uint8_t* out, FieldStats* st, uint8_t* symbolsOut) {
    const TrellisMap& tm = trellisMap();
    std::vector<uint8_t> bytes((size_t)kDataSegs * kSegBytes, 0);
    const int per = 26 * 828;
    static thread_local std::vector<float> xt;
    static thread_local std::vector<uint32_t> decb;
    static thread_local std::vector<uint8_t> path;   // the symbols, in the order of xt
    static_assert(per % 4 == 0, "whole groups of four steps");
    xt.resize((size_t)per * kLanes);
    decb.resize((size_t)per / 4 * kLanes);
    path.resize((size_t)per * kLanes);
    DECT2_STAGE_VAR(stVit, "atsc.trellis");
    for (int blk = 0; blk < 26; blk++)
        for (int e = 0; e < kNumEnc; e++) {
            const float* src = levels + (size_t)(1 + blk * 12) * kSegSyms;
            float* dst = xt.data() + (size_t)blk * 828 * kLanes + e;
            const int* sp = tm.symPos[e];
            for (int k = 0; k < 828; k++) dst[(size_t)k * kLanes] = src[sp[k]];
        }
    int state[kLanes];
    viterbiLanes(xt.data(), per, decb.data(), state);
    for (int t = per; t-- > 0;) {
        const uint32_t* dp = decb.data() + (size_t)(t >> 2) * kLanes;
        const int sh = 24 - 8 * (t & 3);
        uint8_t* out1 = path.data() + (size_t)t * kLanes;
        for (int e = 0; e < kNumEnc; e++) {
            const uint8_t v = kBack.v[state[e] << 8 | (dp[e] >> sh & 255)];
            out1[e] = v >> 2;
            state[e] = v & 3;
        }
    }
    for (int e = 0; e < kNumEnc; e++) {
        const int *sp = tm.symPos[e], *bi = tm.byteIdx[e];
        int before = 0;   // Z2 of the symbol before; the field's first pair is right or not by chance, Reed-Solomon has it
        for (int blk = 0; blk < 26; blk++) {
            const uint8_t* q = path.data() + (size_t)blk * 828 * kLanes + e;
            uint8_t* b = bytes.data() + (size_t)blk * 12 * kSegBytes;
            uint8_t* so = symbolsOut ? symbolsOut + (size_t)(1 + blk * 12) * kSegSyms : nullptr;
            for (int k = 0; k < 828; k += 4) {   // four symbols of an encoder are one byte
                int v = 0;
                for (int j = k; j < k + 4; j++) {
                    const int sym = q[(size_t)j * kLanes], z = sym >> 2;
                    v = v << 2 | (z ^ before) << 1 | (sym >> 1 & 1);
                    before = z;
                    if (so) so[sp[j]] = (uint8_t)sym;
                }
                b[bi[k]] = (uint8_t)v;
            }
        }
    }
    stVit.stop();
    DECT2_STAGE_VAR(stDil, "atsc.deinterleave");
    dil_.syncCommutator();
    std::vector<uint8_t> de(bytes.size());
    dil_.process(bytes.data(), de.data(), bytes.size());
    stDil.stop();
    DECT2_STAGE("atsc.rs");
    int written = 0;
    for (int j = 0; j < kDataSegs; j++) {
        if (warm_ > 0) { warm_--; continue; }
        uint8_t blk[kSegBytes];
        memcpy(blk, &de[(size_t)j * kSegBytes], kSegBytes);
        const int r = rsDecode(blk);
        if (st) { st->segments++; if (r == 0) st->rsClean++; else if (r > 0) { st->rsCorrected++; st->bytesCorrected += r; } else st->rsFailed++; }
        uint8_t m[187];
        memcpy(m, blk, 187);
        if (j == kDelaySegs) rnd_.reset();   // the packet that was first in its field
        rnd_.apply(m, 187);
        uint8_t* o = out + (size_t)written * kTsBytes;
        o[0] = 0x47;
        memcpy(o + 1, m, 187);
        if (r < 0) o[1] |= 0x80;
        written++;
    }
    return written;
}

} // namespace atsc
} // namespace dect2
