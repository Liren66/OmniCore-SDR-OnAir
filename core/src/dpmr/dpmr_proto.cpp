// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// dPMR air interface helpers (see dpmr_proto.h).
#include "dect2/dpmr/dpmr_proto.h"
#include "dect2/common/bits.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dect2 {
namespace dpmr {

namespace {
template <int N> struct Sync {
    int s[N];
    constexpr Sync(uint64_t v) : s{} { for (int i = 0; i < N; i++) { const int d = (int)((v >> (2 * (N - 1 - i))) & 3); s[i] = d == 1 ? 3 : d == 0 ? 1 : d == 2 ? -1 : -3; } }
};
constexpr Sync<kFsLong> gFs1(0x57FF5F75D577ull), gFs3(0x7DFFD5F55D5Full), gFs4(0xFD55F5DF7FDDull);
constexpr Sync<kFsShort> gFs2(0x5FF7D7ull), gFs2Etsi(0x5FF77Dull), gFs3Etsi(0x7DDFF5ull);
// the parity pattern (syndrome) of each data bit, per Form; the second row is table 7.2 of TS 102 658
const uint8_t kSyn[2][8] = {{0x3, 0x5, 0x6, 0x7, 0x9, 0xA, 0xB, 0xC}, {0xE, 0x7, 0xA, 0x5, 0xB, 0xC, 0x6, 0x3}};
// TS 102 658 table 6.1: channel codes 0 to 63, twelve dibits each, all on the outer levels (01 or 11)
const uint32_t kChannelCode[64] = {
    0x575F77, 0x577577, 0x57DD75, 0x57F775, 0x55577D, 0x557D7D, 0x55D57F, 0x55FF7F,
    0x5F555F, 0x5F7F5F, 0x5FD75D, 0x5FFD5D, 0x5D5D55, 0x5D7755, 0x5DDF57, 0x5DF557,
    0x775DD7, 0x7777D7, 0x77DFD5, 0x77F5D5, 0x7555DD, 0x757FDD, 0x75D7DF, 0x75FDDF,
    0x7F57FF, 0x7F7DFF, 0x7FD5FD, 0x7FFFFD, 0x7D5FF5, 0x7D75F5, 0x7DDDF7, 0x7DF7F7,
    0xD755F7, 0xD77FF7, 0xD7D7F5, 0xD7FDF5, 0xD55DFD, 0xD577FD, 0xD5DFFF, 0xD5F5FF,
    0xDF5FDF, 0xDF75DF, 0xDFDDDD, 0xDFF7DD, 0xDD57D5, 0xDD7DD5, 0xDDD5D7, 0xDDFFD7,
    0xF75757, 0xF77D57, 0xF7D555, 0xF7FF55, 0xF55F5D, 0xF5755D, 0xF5DD5F, 0xF5F75F,
    0xFF5D7F, 0xFF777F, 0xFFDF7D, 0xFFF57D, 0xFD5575, 0xFD7F75, 0xFDD777, 0xFDFD77,
};
uint32_t crcGen(const uint8_t* b, int n, int deg, uint32_t poly, uint32_t init) {
    uint32_t r = init;
    const uint32_t top = 1u << (deg - 1), mask = (1u << deg) - 1;
    for (int i = 0; i < n; i++) { const bool f = ((r & top) != 0) != (b[i] != 0); r = (r << 1) & mask; if (f) r ^= poly; }
    return r;
}
void put(uint8_t* b, int& p, uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) b[p++] = (uint8_t)((v >> i) & 1); }
uint32_t get(const uint8_t* b, int& p, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) v = (v << 1) | b[p++]; return v; }
} // namespace

const int kFs1[kFsLong] = {gFs1.s[0], gFs1.s[1], gFs1.s[2], gFs1.s[3], gFs1.s[4], gFs1.s[5], gFs1.s[6], gFs1.s[7], gFs1.s[8], gFs1.s[9], gFs1.s[10], gFs1.s[11],
                           gFs1.s[12], gFs1.s[13], gFs1.s[14], gFs1.s[15], gFs1.s[16], gFs1.s[17], gFs1.s[18], gFs1.s[19], gFs1.s[20], gFs1.s[21], gFs1.s[22], gFs1.s[23]};
const int kFs3[kFsLong] = {gFs3.s[0], gFs3.s[1], gFs3.s[2], gFs3.s[3], gFs3.s[4], gFs3.s[5], gFs3.s[6], gFs3.s[7], gFs3.s[8], gFs3.s[9], gFs3.s[10], gFs3.s[11],
                           gFs3.s[12], gFs3.s[13], gFs3.s[14], gFs3.s[15], gFs3.s[16], gFs3.s[17], gFs3.s[18], gFs3.s[19], gFs3.s[20], gFs3.s[21], gFs3.s[22], gFs3.s[23]};
const int kFs4[kFsLong] = {gFs4.s[0], gFs4.s[1], gFs4.s[2], gFs4.s[3], gFs4.s[4], gFs4.s[5], gFs4.s[6], gFs4.s[7], gFs4.s[8], gFs4.s[9], gFs4.s[10], gFs4.s[11],
                           gFs4.s[12], gFs4.s[13], gFs4.s[14], gFs4.s[15], gFs4.s[16], gFs4.s[17], gFs4.s[18], gFs4.s[19], gFs4.s[20], gFs4.s[21], gFs4.s[22], gFs4.s[23]};
const int kFs2[kFsShort] = {gFs2.s[0], gFs2.s[1], gFs2.s[2], gFs2.s[3], gFs2.s[4], gFs2.s[5], gFs2.s[6], gFs2.s[7], gFs2.s[8], gFs2.s[9], gFs2.s[10], gFs2.s[11]};
const int kFs2Etsi[kFsShort] = {gFs2Etsi.s[0], gFs2Etsi.s[1], gFs2Etsi.s[2], gFs2Etsi.s[3], gFs2Etsi.s[4], gFs2Etsi.s[5],
                                gFs2Etsi.s[6], gFs2Etsi.s[7], gFs2Etsi.s[8], gFs2Etsi.s[9], gFs2Etsi.s[10], gFs2Etsi.s[11]};
const int kFs3Etsi[kFsShort] = {gFs3Etsi.s[0], gFs3Etsi.s[1], gFs3Etsi.s[2], gFs3Etsi.s[3], gFs3Etsi.s[4], gFs3Etsi.s[5],
                                gFs3Etsi.s[6], gFs3Etsi.s[7], gFs3Etsi.s[8], gFs3Etsi.s[9], gFs3Etsi.s[10], gFs3Etsi.s[11]};

void ccSymbols(int cc, int out[kCcSym], Form form) {
    if (form == kFormEtsi) {
        for (int i = 0; i < kCcSym; i++) out[i] = dibitToSym((int)((kChannelCode[cc & 63] >> (2 * (kCcSym - 1 - i))) & 3));
        return;
    }
    for (int i = 0; i < 6; i++) { const bool b = (cc >> (5 - i)) & 1; out[2 * i] = b ? 3 : -3; out[2 * i + 1] = b ? -3 : 3; }
}
int ccDecode(const float* v, float* score, Form form) {
    int cc = 0; float sc = 0;
    if (form == kFormEtsi) {
        sc = -1e30f;
        for (int c = 0; c < 64; c++) {
            float m = 0;
            for (int i = 0; i < kCcSym; i++) m += ((kChannelCode[c] >> (2 * (kCcSym - 1 - i) + 1)) & 1) ? -v[i] : v[i];
            if (m > sc) { sc = m; cc = c; }
        }
        if (score) *score = sc / 36.f;
        return cc;
    }
    for (int i = 0; i < 6; i++) { const float d = v[2 * i] - v[2 * i + 1]; if (d > 0) cc |= 1 << (5 - i); sc += std::fabs(d); }
    if (score) *score = sc / 36.f;   // 1 for a clean code
    return cc;
}

uint32_t crc8(const uint8_t* b, int n) { return crcGen(b, n, 8, 0x07, 0); }
uint32_t crc7(const uint8_t* b, int n) { return crcGen(b, n, 7, 0x09, 0); }
uint32_t crc16(const uint8_t* b, int n) { return crcGen(b, n, 16, 0x1021, 0xFFFF); }

void hamEncode(const uint8_t d[8], uint8_t c[12], Form form) {
    uint8_t p = 0;
    for (int i = 0; i < 8; i++) { c[i] = d[i] & 1; if (c[i]) p ^= kSyn[form][i]; }
    for (int i = 0; i < 4; i++) c[8 + i] = (p >> (3 - i)) & 1;
}
int hamDecode(uint8_t c[12], Form form) {
    uint8_t s = 0;
    for (int i = 0; i < 8; i++) if (c[i]) s ^= kSyn[form][i];
    for (int i = 0; i < 4; i++) if (c[8 + i]) s ^= (uint8_t)(1 << (3 - i));
    if (!s) return 0;
    for (int i = 0; i < 8; i++) if (kSyn[form][i] == s) { c[i] ^= 1; return 1; }
    for (int i = 0; i < 4; i++) if ((1 << (3 - i)) == s) { c[8 + i] ^= 1; return 1; }
    return -1;
}

// Figure 7.1 of TS 102 658: the feedback is stage S1 (the output, bit 0 here) with S5; the old form takes S6
void pn9(uint8_t* out, int n, Form form) {
    uint32_t s = 0x1FF;
    const int tap = form == kFormEtsi ? 4 : 5;
    for (int i = 0; i < n; i++) { out[i] = (uint8_t)(s & 1); const uint32_t f = (s ^ (s >> tap)) & 1; s = (s >> 1) | (f << 8); }
}

void blockEncode(const uint8_t* info, int nW, uint8_t* air, Form form, int pnFrom) {
    uint8_t c[12], pn[512];
    pn9(pn, pnFrom + 12 * nW, form);
    for (int w = 0; w < nW; w++) { hamEncode(info + 8 * w, c, form); for (int k = 0; k < 12; k++) air[k * nW + w] = c[k]; }
    for (int i = 0; i < 12 * nW; i++) air[i] ^= pn[pnFrom + i];
}
// Soft decision: every word is the codeword closest to the received values (all 256 tried, the correlation with the soft values), which
// also repairs most double errors that the hard decoder can only detect. A word more than two bits from the hard decisions is not trusted.
// Returns the bits corrected in the word.
static int wordDecodeSoft(const float s[12], Form form, uint8_t* info) {
    static const struct Table {
        uint16_t cw[2][256];
        Table() {
            for (int f = 0; f < 2; f++)
                for (int v = 0; v < 256; v++) {
                    uint8_t d[8], c[12];
                    for (int i = 0; i < 8; i++) d[i] = (uint8_t)((v >> (7 - i)) & 1);
                    hamEncode(d, c, (Form)f);
                    uint16_t w = 0;
                    for (int k = 0; k < 12; k++) w = (uint16_t)((w << 1) | c[k]);
                    cw[f][v] = w;
                }
        }
    } tab;
    uint16_t hard = 0;
    for (int k = 0; k < 12; k++) hard = (uint16_t)((hard << 1) | (s[k] > 0 ? 1 : 0));
    int best = 0;
    float bm = -1e30f;
    for (int v = 0; v < 256; v++) {
        const uint16_t c = tab.cw[form][v];
        float m = 0;
        for (int k = 0; k < 12; k++) m += ((c >> (11 - k)) & 1) ? s[k] : -s[k];
        if (m > bm) { bm = m; best = v; }
    }
    for (int i = 0; i < 8; i++) info[i] = (uint8_t)((best >> (7 - i)) & 1);
    return bits::popcount((uint32_t)(tab.cw[form][best] ^ hard));
}
int blockDecodeSoft(const float* soft, int nW, uint8_t* info, Form form, int pnFrom) {
    uint8_t pn[512];
    pn9(pn, pnFrom + 12 * nW, form);
    int fixed = 0;
    bool bad = false;
    for (int w = 0; w < nW; w++) {
        float s[12];
        for (int k = 0; k < 12; k++) s[k] = pn[pnFrom + k * nW + w] ? -soft[k * nW + w] : soft[k * nW + w];
        const int dist = wordDecodeSoft(s, form, info + 8 * w);
        if (dist > 2) bad = true; else fixed += dist;
    }
    return bad ? -1 : fixed;
}

int blockDecode(const uint8_t* air, int nW, uint8_t* info, Form form) {
    uint8_t c[12], pn[512];
    pn9(pn, 12 * nW, form);
    int fixed = 0; bool bad = false;
    for (int w = 0; w < nW; w++) {
        for (int k = 0; k < 12; k++) c[k] = (air[k * nW + w] ^ pn[k * nW + w]) & 1;
        const int r = hamDecode(c, form);
        if (r < 0) bad = true; else fixed += r;
        memcpy(info + 8 * w, c, 8);
    }
    return bad ? -1 : fixed;
}

// The F field of the standard (5.5.6): 00 all call, 01 peer to peer. Only the called number tells a group: a "*" (10) in one of its last four
// digits (A.1.2.1.1.1, mapped to 24 bits by A.1.2.1.1.6.1), or one of the all-talkgroup numbers (tables A.3 and A.4).
int etsiCallType(int format, uint32_t called) {
    if (format == 0 || (called >= 0xF8339C && called <= 0xF833A6)) return kAllCall;
    uint32_t v = called;
    if (v < 14641000u) for (int i = 0; i < 4; i++, v /= 11) if (v % 11 == 10) return kGroup;
    return kPeer;
}

void headerBits(const Header& h, uint8_t b[80], Form form) {
    int p = 0;
    if (form == kFormEtsi) {   // table 5.2 of TS 102 490, 5.5.19 of TS 102 658: M, V, F, EP, PM and 11 bits of message information
        put(b, p, (uint32_t)h.type, 4); put(b, p, h.called & 0xFFFFFF, 24); put(b, p, h.own & 0xFFFFFF, 24);
        put(b, p, (uint32_t)h.commMode, 3); put(b, p, (uint32_t)h.version, 2); put(b, p, h.callType == kAllCall ? 0 : 1, 2);
        put(b, p, h.emergency, 1); put(b, p, 0, 1); put(b, p, (uint32_t)h.extra & 0x7FF, 11);
        put(b, p, crc8(b, 72), 8);
        return;
    }
    put(b, p, (uint32_t)h.type, 4); put(b, p, h.called & 0xFFFFFF, 24); put(b, p, h.own & 0xFFFFFF, 24);
    put(b, p, (uint32_t)h.commMode, 3); put(b, p, (uint32_t)h.callType, 2); put(b, p, h.emergency, 1); put(b, p, (uint32_t)h.extra & 0xFF, 8); put(b, p, 0, 6);
    put(b, p, crc8(b, 72), 8);
}
bool headerParse(const uint8_t b[80], Header& h, Form form) {
    int p = 72;
    if (get(b, p, 8) != crc8(b, 72)) return false;
    p = 0;
    h.type = (int)get(b, p, 4); h.called = get(b, p, 24); h.own = get(b, p, 24);
    if (form == kFormEtsi) {
        h.commMode = (int)get(b, p, 3); h.version = (int)get(b, p, 2); h.callType = etsiCallType((int)get(b, p, 2), h.called);
        h.emergency = get(b, p, 1); get(b, p, 1); h.extra = (int)get(b, p, 11);
        return h.type <= kEtsiTypeMax && h.commMode <= kService;
    }
    h.commMode = (int)get(b, p, 3); h.callType = (int)get(b, p, 2); h.emergency = get(b, p, 1); h.extra = (int)get(b, p, 8);
    return h.type <= kHdrStatus && h.commMode <= kVoiceData && h.callType <= kAllCall;
}

void cchBits(const Cch& c, uint8_t b[48], Form form) {
    int p = 0;
    put(b, p, (uint32_t)c.frame, 2); put(b, p, (uint32_t)c.idPart, 12); put(b, p, (uint32_t)c.commMode, 3); put(b, p, (uint32_t)c.version, 2);
    put(b, p, form == kFormEtsi ? (c.callType == kAllCall ? 0u : 1u) : (uint32_t)c.callType, 2); put(b, p, c.emergency, 1); put(b, p, 0, 1); put(b, p, c.slowData & 0x3FFFF, 18);
    put(b, p, crc7(b, 41), 7);
}
bool cchParse(const uint8_t b[48], Cch& c, Form form) {
    int p = 41;
    if (get(b, p, 7) != crc7(b, 41)) return false;
    p = 0;
    c.frame = (int)get(b, p, 2); c.idPart = (int)get(b, p, 12); c.commMode = (int)get(b, p, 3); c.version = (int)get(b, p, 2);
    c.callType = (int)get(b, p, 2); c.emergency = get(b, p, 1); get(b, p, 1); c.slowData = get(b, p, 18);
    if (form == kFormEtsi) c.callType = c.callType == 0 ? kAllCall : kPeer;   // a group shows in the called id, which takes two frames
    return c.commMode <= kVoiceData;
}

void endBits(const End& e, uint8_t b[48]) {
    int p = 0;
    put(b, p, (uint32_t)e.type, 2); put(b, p, e.own & 0xFFFFFF, 24); put(b, p, 0, 15); put(b, p, crc7(b, 41), 7);
}
bool endParse(const uint8_t b[48], End& e) {
    int p = 41;
    if (get(b, p, 7) != crc7(b, 41)) return false;
    p = 0;
    e.type = (int)get(b, p, 2); e.own = get(b, p, 24);
    return true;
}

// The standard's end frame (5.3, 7.7): 17 bits and a CRC-7 in three Hamming words, sent twice, scrambled but not interleaved
void endEncodeEtsi(const End& e, uint8_t air[72]) {
    uint8_t b[24], pn[72];
    int p = 0;
    put(b, p, (uint32_t)e.type, 2); put(b, p, 0, 2); put(b, p, 0, 4); put(b, p, (uint32_t)e.status, 5); put(b, p, 0, 4);
    put(b, p, crc7(b, 17), 7);
    for (int w = 0; w < 3; w++) hamEncode(b + 8 * w, air + 12 * w, kFormEtsi);
    memcpy(air + 36, air, 36);
    pn9(pn, 72, kFormEtsi);
    for (int i = 0; i < 72; i++) air[i] ^= pn[i];
}
int endDecodeEtsi(const float soft[72], End& e) {
    uint8_t b[24], pn[72];
    pn9(pn, 72, kFormEtsi);
    int fixed = 0, p = 17;
    for (int w = 0; w < 3; w++) {
        float s[12];
        for (int k = 0; k < 12; k++) { const int i = 12 * w + k, j = i + 36; s[k] = (pn[i] ? -soft[i] : soft[i]) + (pn[j] ? -soft[j] : soft[j]); }
        const int dist = wordDecodeSoft(s, kFormEtsi, b + 8 * w);
        if (dist > 2) return -1;
        fixed += dist;
    }
    if (get(b, p, 7) != crc7(b, 17)) return -1;
    p = 0;
    e.type = (int)get(b, p, 2); get(b, p, 6); e.status = (int)get(b, p, 5); e.own = 0;
    return fixed;
}

// Type 2 data (11.3 of TS 102 658, 9.3 of TS 102 490): five bytes, a null bit and a CRC-7
void data2Bits(const uint8_t bytes[5], uint8_t b[48]) {
    int p = 0;
    for (int i = 0; i < 5; i++) put(b, p, bytes[i], 8);
    put(b, p, 0, 1); put(b, p, crc7(b, 41), 7);
}
bool data2Parse(const uint8_t b[48], uint8_t bytes[5]) {
    int p = 41;
    if (get(b, p, 7) != crc7(b, 41)) return false;
    p = 0;
    for (int i = 0; i < 5; i++) bytes[i] = (uint8_t)get(b, p, 8);
    return true;
}

void dataBits(int block, const std::string& t, uint8_t b[192]) {
    int p = 0;
    put(b, p, (uint32_t)block & 0xFF, 8);
    for (int i = 0; i < 21; i++) put(b, p, i < (int)t.size() ? (uint8_t)t[(size_t)i] : 0, 8);
    put(b, p, crc16(b, 176), 16);
}
bool dataParse(const uint8_t b[192], int& block, std::string& t) {
    int p = 176;
    if (get(b, p, 16) != crc16(b, 176)) return false;
    p = 0;
    block = (int)get(b, p, 8);
    t.clear();
    for (int i = 0; i < 21; i++) { const char ch = (char)get(b, p, 8); if (ch) t += (ch >= 32 && ch < 127) ? ch : '.'; }
    return true;
}
void dataBytes(const uint8_t b[192], uint8_t out[21]) {
    int p = 8;
    for (int i = 0; i < 21; i++) out[i] = (uint8_t)get(b, p, 8);
}

const char* hdrTypeName(int t, Form form) {
    if (form == kFormEtsi) {   // table 5.11 of TS 102 490, table 5.3 of TS 102 658
        static const char* e[] = {"call", "connection request", "unconnect", "acknowledge", "system request", "system acknowledge",
                                  "system delivery", "status", "status request", "base station command", "base station access"};
        return t >= 0 && t <= kEtsiTypeMax ? e[t] : "?";
    }
    static const char* n[] = {"call", "connection request", "unconnect", "acknowledge", "system request", "status"};
    return t >= 0 && t <= kHdrStatus ? n[t] : "?";
}
const char* commModeName(int m) {
    static const char* n[] = {"voice", "voice + slow data", "data type 1", "data type 2", "packet data", "voice + data"};
    return m >= 0 && m <= kVoiceData ? n[m] : "?";
}
const char* callTypeName(int t) { return t == kIndividual ? "individual" : t == kGroup ? "group" : t == kAllCall ? "all call" : t == kPeer ? "peer to peer" : "?"; }
double pmr446Mhz(int ch) { return 446.103125 + (ch - 1) * 0.00625; }
std::string idText(uint32_t id) {
    if (id == 0xFFFFFF) return "ALL";
    char b[16];
    snprintf(b, sizeof b, "%08u", id);
    return b;
}

} // namespace dpmr
} // namespace dect2
