// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The bit positions of HD Radio transfer frames, the station information check and the marker spacing of the data channel, against fixed numbers that do not come from OnAir's own
// encoder. A receiver and a test signal that share a wrong table agree with each other and hear no station (5.2: no sound on any station).
#include "dect2/hdr/hdr_fec.h"
#include "dect2/hdr/hdr_framing.h"
#include "dect2/hdr/hdr_l2_frame.h"
#include "dect2/hdr/hdr_sis.h"
#include <cstdio>
#include <vector>
using namespace dect2::hdr;
#include "../common/test_util.h"

// every byte of a frame is sent least significant bit first; `first` is where h0 arrives, `last` where the last header bit does
static void frame(int bits, int first, int step, int count, int last) {
    std::vector<uint8_t> b((size_t)bits, 0), pdu;
    for (int h = 0; h < count; h++) b[(size_t)(first + h * step)] = (kPciAudioFixed >> (23 - h)) & 1;
    uint32_t pci = 0, seq = 0;
    CHECK(unpackTransfer(b.data(), bits, pdu, pci), "%d bits: no header table", bits);
    CHECK(first + (count - 1) * step == last, "%d bits: the last header bit of the test's own table", bits);
    CHECK(matchPci(pci, count, seq) == 0 && seq == kPciAudioFixed, "%d bits: header %06X read", bits, pci);
    size_t set = 0;
    for (uint8_t v : pdu) set += v != 0;
    CHECK(set == 0 && (int)pdu.size() == (bits - count) / 8, "%d bits: %zu payload bytes hold header bits, %zu bytes", bits, set, pdu.size());

    // in front of the first header bit the payload bytes are the frame's bytes; behind it they are one bit late
    auto oneBit = [&](int at) {
        std::vector<uint8_t> x((size_t)bits, 0);
        x[(size_t)at] = 1;
        unpackTransfer(x.data(), bits, pdu, pci);
        int found = -1;
        for (size_t i = 0; i < pdu.size(); i++)
            for (int k = 0; k < 8; k++) if (pdu[i] >> k & 1) found = found < 0 ? (int)i * 8 + k : -2;
        return found;
    };
    for (int i : {0, 1, 7, 8, 15, 119}) CHECK(oneBit(i) == i, "%d bits: frame bit %d is payload bit %d", bits, i, oneBit(i));
    const int byte = first / 8;                                     // holds h0 and the first 7 bits of payload byte `byte`
    CHECK(oneBit(first - 1) == byte * 8 + 7, "%d bits: bit in front of h0 is payload bit %d", bits, oneBit(first - 1));
    CHECK(oneBit(first - 7) == byte * 8 + 1, "%d bits: first bit of h0's byte is payload bit %d", bits, oneBit(first - 7));
    CHECK(oneBit(first + 8) == byte * 8, "%d bits: the top bit of the next byte is payload bit %d", bits, oneBit(first + 8));

    std::vector<uint8_t> in((size_t)pduBytes(bits)), back((size_t)bits), out;
    for (size_t i = 0; i < in.size(); i++) in[i] = (uint8_t)(i * 37 + i / 251 + 11);
    packTransfer(in, kPciAudioOpp, bits, back.data());
    CHECK(unpackTransfer(back.data(), bits, out, pci) && out == in, "%d bits: round trip", bits);
}

static void check12() {
    std::vector<uint8_t> z(80, 0);
    CHECK(crc12(z.data()) == 0x955, "an empty message: %03X", crc12(z.data()));
    z[0] = 1;
    CHECK(crc12(z.data()) == 0x945, "bit 0 alone: %03X", crc12(z.data()));
    z[0] = 0; z[67] = 1;
    CHECK(crc12(z.data()) == 0x8CB, "bit 67 alone: %03X", crc12(z.data()));
    for (int i = 0; i < 68; i++) z[(size_t)i] = (uint8_t)((i * i + i / 3) & 1);
    CHECK(crc12(z.data()) == 0x68D, "a pattern: %03X", crc12(z.data()));
    putCrc12(z.data());
    unsigned v = 0;
    for (int i = 68; i < 80; i++) v = v << 1 | z[(size_t)i];
    CHECK(v == 0x68D, "sent as %03X", v);
}

// The data channel: a marker in front of every 255-byte block (the stations), or of up to four
static void blocks(int perMarker) {
    std::vector<uint8_t> sub, want;
    for (int b = 0; b < 8; b++) {
        if (b % perMarker == 0) for (uint8_t m : {0x7D, 0x3A, 0xE2, 0x42}) sub.push_back(m);
        for (int i = 0; i < 255; i++) { sub.push_back((uint8_t)(b * 31 + i % 100)); want.push_back(sub.back()); }
    }
    std::vector<uint8_t> ccc = {0x7E};
    while (ccc.size() < 24) hdlcAppend(ccc, {0x00, 0x00, 0x00, (uint8_t)sub.size(), (uint8_t)(sub.size() >> 8)});
    ccc.resize(24);
    std::vector<uint8_t> pdu(1000, 0);
    pdu.insert(pdu.end(), sub.begin(), sub.end());
    pdu.insert(pdu.end(), ccc.begin(), ccc.end());
    pdu.push_back(0xCC);
    FixedReader r;
    std::vector<uint8_t> got;
    size_t took = 0;
    for (int i = 0; i < 4; i++) {
        got.clear();
        took = r.push(pdu.data(), pdu.size(), [&](int, const uint8_t* p, size_t n) { got.insert(got.end(), p, p + n); });
    }
    CHECK(took == sub.size() + 25 && got == want, "%d blocks a marker: %zu bytes taken, %zu of %zu data bytes", perMarker, took, got.size(), want.size());
}

// The short name and the slogan share message 8: frame number (4 bits), name / slogan flag, then the fields of that frame. A sender and a receiver
// with the same mistake agree with each other, so the bits themselves are checked here.
static void nameFields() {
    const auto bits = [](const uint8_t* p, int at, int n) { int v = 0; for (int i = 0; i < n; i++) v = v << 1 | p[at + i]; return v; };
    SisConfig c;
    c.name = "OnAir HD"; c.slogan = "The best of radio";   // 8 characters: 2 frames; 17: 3 frames
    SisEncoder e(c);
    SisDecoder d;
    dect2::HdrTelemetry t;
    int seen = 0;
    for (int i = 0; i < 12; i++) {
        uint8_t b[80];
        e.next(b);
        CHECK(d.push(b), "PDU %d: the checksum", i);
        if (bits(b, 2, 4) != 8) continue;
        const int frame = bits(b, 6, 4), slogan = b[10];
        seen |= 1 << (frame + (slogan ? 4 : 0));
        if (!slogan && frame == 0) CHECK(bits(b, 11, 3) == 0 && bits(b, 15, 1) == 1 && bits(b, 16, 8) == 'O', "the name's first frame");
        if (!slogan && frame == 1) CHECK(bits(b, 16, 8) == 'H', "the name's second frame");
        if (slogan && frame == 0) CHECK(bits(b, 17, 7) == 17 && bits(b, 24, 8) == 'T', "the slogan's first frame");
        if (slogan && frame == 1) CHECK(bits(b, 16, 8) == 'e', "the slogan's second frame");
    }
    CHECK(seen == 0x73, "frames seen %02X", seen);
    d.fill(t);
    CHECK(t.stationName == "OnAir HD" && t.slogan == "The best of radio", "name '%s' slogan '%s'", t.stationName.c_str(), t.slogan.c_str());
}

int main() {
    nameFields();
    frame(146176, 116183, 1248, 24, 144887);   // FM P1
    frame(4608, 127, 184, 24, 4359);           // FM P3 and P4 (MP3, MP11)
    frame(2304, 127, 88, 24, 2151);            // FM P3 (MP2)
    frame(3750, 127, 160, 22, 3487);           // AM P1
    frame(24000, 127, 992, 24, 22943);         // AM P3 (MA1)
    frame(30000, 127, 1240, 24, 28647);        // AM P3 (MA3)
    check12();
    blocks(1);
    blocks(4);
    return testSummary("hdr frame");
}
