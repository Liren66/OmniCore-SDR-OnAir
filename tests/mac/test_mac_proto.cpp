// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MAC/packet codes: Golay header, BCH of line 625, Hamming 8/4, CRC, interleaving, companded sound blocks, SI data groups.
#include "dect2/mac/mac_proto.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
using namespace dect2;
using namespace dect2::mac;
#include "../common/test_util.h"

int main() {
    std::mt19937 rng(7);
    // Golay (23,12): every 12-bit word, three errors corrected
    {
        int bad = 0;
        for (int w = 0; w < 4096; w++) {
            uint8_t info[12], cw[23], out[12];
            for (int i = 0; i < 12; i++) info[i] = (w >> i) & 1;
            golay23Encode(info, cw);
            for (int k = 0; k < 3; k++) cw[rng() % 23] ^= 1;
            golay23Decode(cw, out);
            if (memcmp(info, out, 12)) bad++;
        }
        CHECK(bad == 0, "golay: %d words wrong", bad);
    }
    // BCH (71,57) / (94,80): clean, one error corrected, two detected (mostly)
    for (int n : {71, 94}) {
        const int k = n - 14;
        int bad = 0, det = 0;
        for (int t = 0; t < 300; t++) {
            uint8_t m[94], cw[94], c2[94];
            for (int i = 0; i < k; i++) m[i] = rng() & 1;
            bchEncode(m, k, cw);
            memcpy(c2, cw, 94);
            if (bchDecode(c2, n) != 0) bad++;
            c2[rng() % n] ^= 1;
            if (bchDecode(c2, n) != 1 || memcmp(c2, cw, (size_t)n)) bad++;
            const int a = (int)(rng() % n); int b = (int)(rng() % n); if (b == a) b = (a + 1) % n;
            c2[a] ^= 1; c2[b] ^= 1;
            if (bchDecode(c2, n) == -1 || memcmp(c2, cw, (size_t)n)) det++;
        }
        CHECK(bad == 0, "bch %d: %d failures", n, bad);
        CHECK(det > 250, "bch %d: two errors seen in only %d of 300", n, det);
    }
    // Hamming 8/4 (Part 3 Table 4 values) and its single-error correction
    {
        CHECK(ham84(0) == 0x15 && ham84(1) == 0x02 && ham84(15) == 0xEA, "ham84 table: %02X %02X %02X", ham84(0), ham84(1), ham84(15));
        int bad = 0;
        for (int d = 0; d < 16; d++) for (int b = -1; b < 8; b++) if (unham84((uint8_t)(ham84(d) ^ (b >= 0 ? 1 << b : 0))) != d) bad++;
        CHECK(bad == 0, "unham84: %d", bad);
    }
    // interleaving is a permutation; packets survive the round trip
    {
        const auto& p = interleave();
        std::vector<int> seen(kPacketBits, 0);
        for (int v : p) seen[(size_t)v]++;
        bool ok = p.size() == (size_t)kPacketBits && p[0] == 0 && p[1] == 94 && p[8] == 1;
        for (int s : seen) ok &= s == 1;
        CHECK(ok, "interleave");
        Packet a; a.address = 345; a.ci = 2;
        for (int i = 0; i < kPacketBytes; i++) a.data[i] = (uint8_t)(i * 13 + 1);
        uint8_t bits[kPacketBits];
        packetBits(a, bits);
        bits[5] ^= 1; bits[400] ^= 1;
        Packet b;
        parsePacket(bits, b);
        CHECK(b.address == 345 && b.ci == 2, "packet header %d %d", b.address, b.ci);
    }
    // companded sound: a tone through the 14/10 law, scale factors from the parity bits
    {
        int16_t x[64], y[64];
        double err = 0, sig = 0;
        for (int blk = 0; blk < 20; blk++) {
            const double amp = 8000 * std::pow(0.5, blk % 7);
            for (int i = 0; i < 64; i++) x[i] = (int16_t)std::lround(amp * std::sin(0.2 * (blk * 64 + i)));
            uint8_t b[90];
            const SoundFormat f;
            soundEncode(x, f, b);
            int rg[2];
            const int e = soundDecode(b, f, y, rg);
            CHECK(e == 0, "sound block %d: %d parity errors", blk, e);
            for (int i = 0; i < 64; i++) { err += (x[i] - y[i]) * (double)(x[i] - y[i]); sig += (double)x[i] * x[i]; }
        }
        const double snr = 10 * std::log10(sig / (err + 1));
        CHECK(snr > 45, "companding SNR %.1f dB", snr);
        printf("  companded sound: %.1f dB\n", snr);
    }
    // the sixteen sound formats: block sizes, the address, the round trip, single errors (found with the first level, put right with the second)
    for (int k = 0; k < 16; k++) {
        SoundFormat f, g; f.stereo = k & 1; f.high = !(k & 2); f.linear = k & 4; f.level2 = k & 8;
        CHECK(SoundFormat::fromAddress(f.address(3), g) && g == f && (f.address(3) & 7) == 3, "address %d", f.address(3));
        CHECK(f.samples() * ((f.linear ? 14 : 10) + (f.level2 ? 5 : 1)) + (f.linear == f.level2 ? (f.linear ? 36 : 16) : 0) == f.blockBytes() * 8, "%s: the block is full", f.text().c_str());
        CHECK(f.fits() && f.packetsPerSec() < 82 * 25, "%s: %.0f packets a second", f.text().c_str(), f.packetsPerSec());
        double err = 0, sig = 0; int bad = 0, fixed = 0, wrong = 0;
        for (int blk = 0; blk < 24; blk++) {
            int16_t x[64], y[64], z[64];
            const int n = f.samples();
            for (int i = 0; i < n; i++) {
                const int right = f.stereo && (i & 1), t = f.stereo ? i / 2 : i;
                x[i] = (int16_t)std::lround((right ? 700 : 8000 * std::pow(0.5, blk % 7)) * std::sin((right ? 0.31 : 0.2) * (blk * 64 + t) + 0.5));
            }
            uint8_t b[120];
            soundEncode(x, f, b);
            int fx = 0;
            bad += soundDecode(b, f, y, nullptr, &fx); fixed += fx;
            for (int i = 0; i < n; i++) { err += (x[i] - y[i]) * (double)(x[i] - y[i]); sig += (double)x[i] * x[i]; }
            // one wrong bit in each of four samples, among those the code protects
            const int per = (f.linear ? 14 : 10) + (f.level2 ? 5 : 1), head = f.blockBytes() * 8 - n * per, top = f.linear ? 13 : 9;
            for (int i : {3, 11, 20, 33}) { const int at = head + i * per + top; b[at >> 3] ^= (uint8_t)(1 << (at & 7)); }
            int fx2 = 0;
            const int e2 = soundDecode(b, f, z, nullptr, &fx2);
            if (f.level2) wrong += fx2 != 4 || e2 != 0 || memcmp(y, z, (size_t)n * 2) != 0;
            else wrong += e2 != 4;
        }
        const double snr = 10 * std::log10(sig / (err + 1));
        CHECK(bad == 0 && fixed == 0 && snr > (f.linear ? 90 : 45), "%s: %d errors, %d corrected, %.1f dB", f.text().c_str(), bad, fixed, snr);
        CHECK(wrong == 0, "%s: %d of 24 damaged blocks went wrong", f.text().c_str(), wrong);
        uint8_t bi[kPacketBytes]; bool scr = true;
        soundInterpretation(f, false, bi);
        bi[8] ^= 0x10; bi[11] ^= 2;
        CHECK(soundInterpret(bi, g, scr) && g == f && !scr, "%s: interpretation block", f.text().c_str());
    }
    {   // the usual format's word as real channels send it: BC1, companded, first level, mono, high quality
        uint8_t bi[kPacketBytes];
        soundInterpretation(SoundFormat(), false, bi);
        CHECK((bi[7] << 8 | bi[8]) == 0x0840, "interpretation word %02X%02X", bi[7], bi[8]);
    }
    // the checksum's byte order: low byte first
    {
        const uint8_t d[7] = {0x10, 0x05, 0x01, 0x02, 0x03, 0x04, 0x05};
        CHECK(crc16(d, 7) == 0x4CD5, "crc %04X", crc16(d, 7));
    }
    // D-MAC and D2-MAC bursts, and which of the two sync words a line carries
    CHECK(bitSample(kD, 1) == 0 && lswBit1(kD) == 2 && dataBit1(kD) == 8 && bitSample(kD2, 1) == -2 && dataBit1(kD2) == 7, "burst layout");
    CHECK(lswIsW1(1, 2) && !lswIsW1(1, 1) && lswIsW1(2, 1) && lswIsW1(1, 622) && lswIsW1(1, 623) && !lswIsW1(1, 624) && !lswIsW1(1, 625), "sync words at the end of the frame");
    // the clock
    {
        UdtDecoder d;
        const int64_t t = 1734858123;   // 2024-12-22 09:02:03
        int got = 0;
        for (int i = 7; i < 82; i++) if (d.push(udtGroup(t + i / 25, -7, i % 25))) { got++; CHECK(d.utc == t + i / 25 && d.halfHours == -7, "clock %lld %d", (long long)d.utc, d.halfHours); }
        CHECK(got == 2, "%d clock messages", got);
    }
    // a service-identification data group through the assembler
    {
        SiCommand c; c.ci = kCiTv;
        SiParam s; s.pi = kPiSref; s.field = {1, 'T', 'E', 'S', 'T'};
        SiParam pg; pg.pi = kPiPg;
        SiParam ac; ac.pi = kPiAccm; ac.field = {0x81, 0x5A, kCaEuroCrypt};
        pg.group = {ac};
        c.params = {s, pg};
        auto pks = siDataGroup(3, 5, {c});
        SiAssembler as;
        int tg = -1; std::vector<SiCommand> out; bool got = false;
        int ci = 0;
        for (auto& p : pks) { p.ci = ci++ & 3; got |= as.push(p, tg, out); }
        CHECK(got && tg == 3 && out.size() == 1 && out[0].params.size() == 2, "SI group");
        if (got) {
            CHECK(siText(out[0].params[0].field, 1) == "TEST", "SI name '%s'", siText(out[0].params[0].field, 1).c_str());
            CHECK(out[0].params[1].group.size() == 1 && out[0].params[1].group[0].field[2] == kCaEuroCrypt, "PG / ACCM");
        }
        // the same group in the Golay-coded form: three errors in every word
        {
            SiAssembler gs;
            Packet p = pks[0];
            p.data[0] = kPtBi1;
            uint8_t info[45]; memcpy(info, pks[0].data + 1, 45);
            memset(p.data + 1, 0, 90);
            for (int w = 0; w < 30; w++) {
                uint8_t in[12], cw[24] = {};
                for (int i = 0; i < 12; i++) in[i] = info[(12 * w + i) / 8] >> ((12 * w + i) & 7) & 1;
                golay23Encode(in, cw);
                for (int k = 0; k < 3; k++) cw[rng() % 23] ^= 1;
                for (int i = 0; i < 24; i++) p.data[1 + 3 * w + i / 8] |= (uint8_t)(cw[i] << (i & 7));
            }
            std::vector<SiCommand> o2; int tg2 = -1;
            CHECK(gs.push(p, tg2, o2) && tg2 == 3 && o2.size() == 1 && siText(o2[0].params[0].field, 1) == "TEST", "Golay-coded SI group");
        }
        pks[0].data[30] ^= 4;
        got = false;
        for (auto& p : pks) got |= as.push(p, tg, out);
        CHECK(!got, "a damaged packet was accepted");
    }
    // line 625 special data
    {
        Sdf s; s.chid = 0xBEEF; s.mvscg = 0x1 | 0x2 | 0x4 | 0x10 | (0x6 << 5); s.cafcnt = 0x12345;
        Rdf r[5]; for (int k = 0; k < 5; k++) r[k] = {k + 1, 77, false, 1, 2, 3, 4, 5, 6, true};
        uint8_t b[546];
        line625Encode(s, r, 0x1F, b);
        b[20] ^= 1; b[200] ^= 1;
        Sdf s2; Rdf r2[5]; bool ok = false;
        const int good = line625Decode(b, s2, r2, ok);
        CHECK(ok && good == 6 && s2.chid == 0xBEEF && s2.cafcnt == 0x12345 && r2[2].fcnt == 77 && r2[4].tdmcid == 5, "line 625 (%d good)", good);
        CHECK(s2.wide() && s2.scrambled() && s2.controlled() && s2.singleCut(), "MVSCG flags");
    }
    printf(fails ? "mac proto: %d FAILED\n" : "mac proto: all passed\n", fails);
    return fails ? 1 : 0;
}
