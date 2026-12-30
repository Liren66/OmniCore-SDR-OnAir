// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Kanopus-V deframer works on 64 bits at a time: it must give what a plain one that takes a bit at a time gives, frame for frame and
// block for block, over random data, wrong bits, bit slips, block sizes and a reset. Simulated only.
#include "dect2/xband/kanopus_deframer.h"
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static const int kBits = 3072 * 8;
static const uint8_t kSync[4] = {0b00000100, 0b10110011, 0b11100011, 0b01110101};
static const uint8_t kMask[48] = {0x55,0xE2,0xA4,0x6A,0x30,0xA7,0xDA,0x16,0x24,0x86,0x39,0x07,0x0D,0x1D,0xEC,0x64,0xF0,0x3D,0xD7,0x66,0x98,0x08,0x15,0x94,0xA0,0xBA,0x5B,0x22,0x3E,0x67,0x40,0x1B,0x54,0x3A,0xB7,0x2B,0x9E,0xB0,0x4B,0xD3,0xB6,0xF3,0x8D,0xF1,0xE5,0xC4,0x27,0x36};
static const int kOrder[8] = {1, 0, 3, 2, 5, 4, 7, 6};
using Frames = std::vector<std::vector<uint8_t>>;

// The reference: a bit at a time, a byte for each bit
struct Plain {
    std::vector<uint8_t> hist = std::vector<uint8_t>((size_t)kBits, 0), frm;
    int w = 0, skip = 0, bad = 0, in = 0, pSkip = 0, px = 0, py = 0;
    bool locked = false, have = false, sync = false;
    uint8_t sr[16] = {};
    Frames out;
    void reset() { hist.assign((size_t)kBits, 0); w = skip = bad = in = 0; locked = sync = false; frm.clear(); }
    int at(int i) const { return hist[(size_t)((w + i) % kBits)]; }
    void symbol(int x, int y) {
        if (!have) { have = true; px = x; py = y; return; }
        int a = px ^ x, b = py ^ y;
        if (x != y) std::swap(a, b);
        px = x; py = y;
        bit(a); bit(b ^ 1);
    }
    void bit(int b) {
        hist[(size_t)w] = (uint8_t)b; w = (w + 1) % kBits;
        if (skip > 0) { skip--; return; }
        int e = 0;
        for (int s = 0; s < 4; s++) for (int f = 0; f < 2; f++) for (int k = 0; k < 8; k++) e += at((s * 384 + k) * 8 + f) != (kSync[s] >> (7 - k) & 1);
        if (locked ? e < 10 : e == 0) { locked = true; bad = 0; skip = kBits - 1; take(); }
        else if (locked && ++bad > 10) locked = false;
    }
    void take() {
        for (int j = 0; j < 384; j++) for (int f : kOrder) {
            if (f < 2 && j % 48 == 0) continue;
            int v = 0;
            for (int k = 0; k < 8; k++) v = v << 1 | at(j * 64 + k * 8 + f);
            byte((uint8_t)(v ^ kMask[j % 48]));
        }
    }
    void byte(uint8_t b) {
        for (int i = 0; i < 15; i++) sr[i] = sr[i + 1];
        sr[15] = b;
        if (in > 0) { frm.push_back(b); if (--in == 0) out.push_back(frm); return; }
        if (pSkip > 0) { pSkip--; return; }
        int e = 0;
        for (int i = 0; i < 16; i++) for (int k = 0; k < 8; k++) e += (sr[i] ^ (i & 1 ? 0x0A : 0xF5)) >> k & 1;
        if (sync ? e < 8 : e == 0) { in = 1960 - 16; pSkip = 15; frm.assign(sr, sr + 16); if (e == 0) sync = true; }
        else sync = false;
    }
};

struct Sym { uint8_t x, y; };
// Outer frames around PMSS frames of random bytes; ber: wrong bits; a slip (a bit lost or doubled) about every slipEvery bits, 0: none
static std::vector<Sym> signal(int outer, double ber, int slipEvery, uint32_t seed) {
    std::mt19937 r(seed);
    std::vector<uint8_t> bits(r() % 700);
    for (auto& b : bits) b = r() & 1;
    int inFrame = 0;
    for (int n = 0; n < outer; n++) {
        std::vector<uint8_t> f((size_t)kBits);
        for (int j = 0; j < 384; j++) for (int s : kOrder) {
            if (s < 2 && j % 48 == 0) { for (int k = 0; k < 8; k++) f[(size_t)(j * 64 + k * 8 + s)] = j / 48 < 4 ? kSync[j / 48] >> (7 - k) & 1 : r() & 1; continue; }
            const uint8_t v = (uint8_t)((inFrame < 16 ? (inFrame & 1 ? 0x0A : 0xF5) : (int)(r() & 255)) ^ kMask[j % 48]);
            inFrame = (inFrame + 1) % 1960;
            for (int k = 0; k < 8; k++) f[(size_t)(j * 64 + k * 8 + s)] = v >> (7 - k) & 1;
        }
        bits.insert(bits.end(), f.begin(), f.end());
    }
    std::vector<uint8_t> sent;
    std::uniform_real_distribution<double> u(0, 1);
    for (uint8_t b : bits) {
        if (u(r) < ber) b ^= 1;
        if (slipEvery && r() % (uint32_t)slipEvery == 0) { if (r() & 1) continue; sent.push_back(b); }
        sent.push_back(b);
    }
    std::vector<Sym> out{{1, 0}};
    for (size_t i = 0; i + 1 < sent.size(); i += 2) for (int c = 0; c < 4; c++) {   // the symbol that the differential rule turns into these two bits
        const int x = c >> 1, y = c & 1; int a = out.back().x ^ x, b = out.back().y ^ y;
        if (x != y) std::swap(a, b);
        if (a == sent[i] && b == (sent[i + 1] ^ 1)) { out.push_back({(uint8_t)x, (uint8_t)y}); break; }
    }
    return out;
}

static size_t compare(const char* what, const std::vector<Sym>& s, uint32_t seed, size_t resetAt = 0) {
    size_t frames = 0;
    for (size_t block : {(size_t)1, (size_t)7, (size_t)32, (size_t)33, (size_t)4096, (size_t)0}) {   // 0: another size each time
        std::mt19937 r(seed);
        Plain a; xband::KanopusDeframer b; Frames got;
        b.onFrame = [&](uint8_t* f) { got.emplace_back(f, f + xband::KanopusDeframer::kPmssBytes); f[0] = 0; };
        bool same = true, didReset = resetAt == 0;
        for (size_t i = 0; i < s.size() && same;) {
            const size_t n = std::min(block ? block : r() % 200, s.size() - i);
            for (size_t k = 0; k < n; k++) { a.symbol(s[i + k].x, s[i + k].y); b.symbol(s[i + k].x, s[i + k].y); }
            b.flush();
            i += n;
            same = got.size() == a.out.size() && a.locked == b.locked();
            CHECK(same, "%s, blocks of %zu: %zu frames and lock %d, %zu and %d expected at symbol %zu", what, block, got.size(), b.locked(), a.out.size(), a.locked, i);
            if (!didReset && i >= resetAt) { a.reset(); b.reset(); didReset = true; }
        }
        CHECK(got == a.out, "%s, blocks of %zu: other bytes in the frames", what, block);
        frames = a.out.size();
    }
    printf("  %-32s %zu symbols, %zu frames\n", what, s.size(), frames);
    return frames;
}

int main() {
    CHECK(compare("clean", signal(12, 0, 0, 1), 1) >= 15, "no frames on a clean signal");
    CHECK(compare("1 % wrong bits", signal(20, 0.01, 0, 2), 2) > 5, "no frames with 1 %% wrong bits");
    compare("6 % wrong bits", signal(20, 0.06, 0, 3), 3);     // the sync word goes past its limit now and then
    compare("14 % wrong bits", signal(20, 0.14, 0, 4), 4);
    for (uint32_t seed = 5; seed < 9; seed++) CHECK(compare("bit slips", signal(24, 0.002, 90000, seed), seed) > 3, "no frames between the slips");
    CHECK(compare("reset in the middle", signal(16, 0, 0, 9), 9, 100000) > 10, "no frames around a reset");
    { std::mt19937 r(10); std::vector<Sym> s(300000); for (auto& v : s) v = {(uint8_t)(r() & 1), (uint8_t)(r() >> 5 & 1)}; compare("random data", s, 10); }
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
