// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TETRA SDS text coding schemes (EN 300 392-2 table 29.29): the 7-bit GSM alphabet with its octet packing (clause 29.5.4.2, TS 100 900), ISO 8859-1,
// UCS-2 / UTF-16BE, and a scheme that is shown as hex. Each is a hand-built SDS (D-SDS-DATA, PID 0x02 or 0x09, reserved bit then the 7-bit scheme).
#include "dect2/tetra/tetra_sds.h"
#include "dect2/tetra/tetra_sdstext.h"
#include <cmath>
#include <string>
#include <vector>
using namespace dect2::tetra;
#include "../common/test_util.h"

namespace {
void putBits(Bits& b, uint64_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((uint8_t)((v >> i) & 1)); }

// GSM 7-bit packing by hand: septet k bit j is stream bit 7k + j, stream bit s sits in octet s / 8 at bit s % 8 (least significant first); octets are sent MSB first
Bits pack7(const std::vector<int>& septets) {
    const size_t nbits = septets.size() * 7;
    std::vector<uint8_t> oct((nbits + 7) / 8, 0);
    for (size_t k = 0; k < septets.size(); k++)
        for (int j = 0; j < 7; j++) { const size_t s = 7 * k + j; oct[s / 8] |= (uint8_t)(((septets[k] >> j) & 1) << (s % 8)); }
    Bits b;
    for (uint8_t o : oct) putBits(b, o, 8);
    return b;
}

// a D-SDS-DATA from `issi` with the text coding scheme `tcs` and the payload bits `payload`
Bits sdsWith(int pid, int tcs, const Bits& payload) {
    Bits ud;
    putBits(ud, (uint64_t)tcs & 0x7F, 8);   // reserved bit 0 then the 7-bit scheme
    ud.insert(ud.end(), payload.begin(), payload.end());
    return buildSdsData(2001234, ud, pid);
}

std::vector<int> gsmSeptets(const char* ascii) {   // only the characters used below
    std::vector<int> s;
    for (const char* p = ascii; *p; p++) s.push_back(*p == '@' ? 0x00 : *p);
    return s;
}
}  // namespace

int main() {
    // 7-bit: "hello" packs to E8 32 9B FD 06 (the standard's worked octets), decoded back
    {
        const Bits packed = pack7(gsmSeptets("hello"));
        const std::vector<uint8_t> expect = {0xE8, 0x32, 0x9B, 0xFD, 0x06};
        CHECK(packed.size() == 40, "7-bit packing length %zu", packed.size());
        for (size_t i = 0; i < expect.size() && i * 8 + 8 <= packed.size(); i++) {
            unsigned v = 0;
            for (int k = 0; k < 8; k++) v = v << 1 | packed[i * 8 + k];
            CHECK(v == expect[i], "7-bit octet %zu is %02X", i, v);
        }
        SdsMsg m;
        CHECK(parseSdsData(sdsWith(0x02, 0, packed), m) && m.kind == "text" && m.text == "hello", "7-bit hello, got '%s'", m.text.c_str());
        CHECK(m.callingIssi == 2001234, "issi");
    }
    // 7-bit: the same scheme on PID 0x09 (simple immediate text), a GSM escape to the extension table (EUR, brackets), A umlaut, and an @ at the end
    // dropped as octet padding
    {
        std::vector<int> s = {0x1B, 0x65};                         // escape + EUR sign
        s.push_back(0x1B); s.push_back(0x3C); s.push_back(0x41); s.push_back(0x1B); s.push_back(0x3E);   // [ A ]  ... the A is plain
        s.push_back(0x5B);                                         // A umlaut (GSM 0x5B)
        s.push_back(0x00);                                         // @ as trailing padding
        SdsMsg m;
        CHECK(parseSdsData(sdsWith(0x09, 0, pack7(s)), m) && m.kind == "text", "7-bit escape parsed");
        CHECK(m.text == "\xE2\x82\xAC[A]\xC3\x84", "7-bit extension and umlaut, got '%s'", m.text.c_str());
    }
    // ISO 8859-1 (the 8 bit scheme, value 1): "U" and e acute
    {
        Bits payload;
        putBits(payload, 0x55, 8); putBits(payload, 0xE9, 8);
        SdsMsg m;
        CHECK(parseSdsData(sdsWith(0x02, 1, payload), m) && m.kind == "text" && m.text == "U\xC3\xA9", "8859-1 gives UTF-8, got '%s'", m.text.c_str());
        SdsMsg t;
        CHECK(parseSdsData(buildSdsText(2001234, "Unit 7 on scene"), t) && t.text == "Unit 7 on scene", "buildSdsText round trip");
    }
    // UCS-2 / UTF-16BE (scheme 26): A, euro sign, a surrogate pair (U+1F600) gives one code point
    {
        Bits payload;
        putBits(payload, 0x0041, 16); putBits(payload, 0x20AC, 16); putBits(payload, 0xD83D, 16); putBits(payload, 0xDE00, 16);
        SdsMsg m;
        CHECK(parseSdsData(sdsWith(0x02, 26, payload), m) && m.kind == "text" && m.text == "A\xE2\x82\xAC\xF0\x9F\x98\x80", "UCS-2, got '%s'", m.text.c_str());
    }
    // #973: the other 8-bit alphabets of table 29.29 (2 to 25): ASCII below 0x80, the alphabet's own letters above (8859-2 0xB1 a ogonek,
    // 8859-5 0xBF Cyrillic Pe, 8859-13 0xEB e dot, PC 437 0x81 u umlaut, PC 866 0x80 Cyrillic A, PC 869 0x86 Greek Alpha with tonos)
    {
        struct { int tcs; uint8_t hi; const char* want; } k[] = {
            {2, 0xB1, "A\xC4\x85"}, {5, 0xBF, "A\xD0\x9F"}, {11, 0xEB, "A\xC4\x97"}, {14, 0x81, "A\xC3\xBC"}, {24, 0x80, "A\xD0\x90"}, {25, 0x86, "A\xCE\x86"},
        };
        for (const auto& c : k) {
            Bits payload;
            putBits(payload, 0x41, 8); putBits(payload, c.hi, 8);
            SdsMsg m;
            CHECK(parseSdsData(sdsWith(0x02, c.tcs, payload), m) && m.kind == "text" && m.text == c.want, "coding %d, got '%s'", c.tcs, m.text.c_str());
        }
    }
    // a scheme not decoded here (VISCII, value 27): the bytes as hex
    {
        Bits payload;
        putBits(payload, 0x41, 8); putBits(payload, 0xB1, 8);
        SdsMsg m;
        CHECK(parseSdsData(sdsWith(0x02, 27, payload), m) && m.kind == "text" && m.text == "coding 27, hex 41 B1", "hex fallback, got '%s'", m.text.c_str());
    }
    // a truncated 7-bit message: only the whole septets count (9 bits give one character)
    {
        Bits payload = pack7({0x48});   // 7 bits of H, then the 2 bit tail of the octet
        payload.resize(9);
        SdsMsg m;
        CHECK(parseSdsData(sdsWith(0x02, 0, payload), m) && m.text == "H", "whole septets only, got '%s'", m.text.c_str());
    }
    // #973: text over the transport layer (PID 0x82: SDS-TRANSFER, message reference 7, timestamp, ISO 8859-1), plain ASCII under a
    // user-defined PID (after a header octet), and binary data under that PID still as hex
    {
        Bits ud;
        putBits(ud, 0, 4); putBits(ud, 0, 2); putBits(ud, 0, 1); putBits(ud, 0, 1); putBits(ud, 7, 8);   // SDS-TRANSFER, not stored, reference 7
        putBits(ud, 1, 1); putBits(ud, 1, 7); putBits(ud, 0x123456, 24);                                     // timestamp used, ISO 8859-1, timestamp
        for (const char* c = "Unit 12 on scene"; *c; c++) putBits(ud, (uint8_t)*c, 8);
        SdsMsg m;
        CHECK(parseSdsData(buildSdsData(2001234, ud, 0x82), m) && m.kind == "text" && m.text == "Unit 12 on scene" && m.msgRef == 7, "PID 0x82 text, got '%s'", m.text.c_str());
        Bits raw;
        putBits(raw, 0x05, 8);
        for (const char* c = "PUMP 3 FAULT\r\n"; *c; c++) putBits(raw, (uint8_t)*c, 8);
        putBits(raw, 0, 8);
        CHECK(parseSdsData(buildSdsData(2001234, raw, 0xC3), m) && m.kind == "text" && m.text == "PUMP 3 FAULT \n", "ASCII under PID 0xC3, got '%s'", m.text.c_str());
        Bits bin;
        for (uint8_t v : {0x01, 0x9F, 0x22, 0xE0, 0x10}) putBits(bin, v, 8);
        CHECK(parseSdsData(buildSdsData(2001234, bin, 0xC3), m) && m.text.rfind("PID 0xC3", 0) == 0, "binary under PID 0xC3 stays hex, got '%s'", m.text.c_str());
    }
    // #973: SDS-TRANSFER stored with an external subscriber number as forward address (table 29.18 value 3: 5 digits and a dummy digit), Latin 2
    {
        Bits ud;
        putBits(ud, 0, 4); putBits(ud, 0, 2); putBits(ud, 0, 1); putBits(ud, 1, 1); putBits(ud, 42, 8);   // SDS-TRANSFER, stored, reference 42
        putBits(ud, 3, 5); putBits(ud, 3, 3); putBits(ud, 5, 8);                                             // validity, external number, 5 digits
        for (int d : {1, 1, 2, 3, 4, 0}) putBits(ud, (uint64_t)d, 4);                                        // 11234 and the dummy digit
        putBits(ud, 0, 1); putBits(ud, 2, 7);
        for (uint8_t c : {0x5A, 0x61, 0xBF, 0xF3, 0xB3, 0xE6}) putBits(ud, c, 8);                           // "Zazolc" in ISO 8859-2
        SdsMsg m;
        CHECK(parseSdsData(buildSdsData(2001234, ud, 0x82), m) && m.kind == "text" && m.text == "Za\xC5\xBC\xC3\xB3\xC5\x82\xC4\x87" && m.msgRef == 42,
              "external forward address, got '%s'", m.text.c_str());
    }
    // #973: concatenated text (PID 0x8A, clause 29.5.10): each part decoded on its own with its reference / count / number, joined in any order,
    // a part heard twice counted once; a 16-bit reference and a timestamp
    {
        const std::vector<Bits> parts = buildSdsUdhText(2001234, 5, 77, 1, {{'H', 'e', 'l', 'l', 'o', ' '}, {'w', 'o', 'r'}, {'l', 'd', '!'}});
        CHECK(parts.size() == 3, "three parts");
        SdsMsg p3, p1, p2, whole;
        CHECK(parseSdsData(parts[2], p3) && p3.partKind == 1 && p3.partRef == 77 && p3.partCount == 3 && p3.partSeq == 3 && p3.text == "ld!" && p3.source == "part 3 of 3",
              "UDH part 3: kind %d ref %d %d/%d '%s'", p3.partKind, p3.partRef, p3.partSeq, p3.partCount, p3.text.c_str());
        CHECK(parseSdsData(parts[0], p1) && p1.text == "Hello " && p1.msgRef == 5, "UDH part 1 '%s'", p1.text.c_str());
        CHECK(parseSdsData(parts[1], p2) && p2.text == "wor", "UDH part 2 '%s'", p2.text.c_str());
        SdsJoin j;
        CHECK(!j.add(p3, 9000, 10, whole) && !j.add(p1, 9000, 11, whole) && !j.add(p1, 9000, 12, whole), "not complete yet");
        CHECK(!j.add(p2, 9001, 12, whole), "another address is another message");
        CHECK(j.add(p2, 9000, 13, whole) && whole.kind == "text" && whole.text == "Hello world!" && whole.callingIssi == 2001234 && j.pending() == 1,
              "joined '%s', %zu waiting", whole.text.c_str(), j.pending());
        CHECK(!j.add(p1, 9001, 13 + SdsJoin::kLifeSec + 1, whole) && j.pending() == 1, "an old part is dropped");
        Bits ud;
        putBits(ud, 0, 4); putBits(ud, 0, 4); putBits(ud, 1, 8);
        putBits(ud, 1, 1); putBits(ud, 1, 7); putBits(ud, 0xABCDEF, 24);
        putBits(ud, 6, 8); putBits(ud, 8, 8); putBits(ud, 4, 8); putBits(ud, 0x1234, 16); putBits(ud, 2, 8); putBits(ud, 2, 8);
        for (const char* c = "bye"; *c; c++) putBits(ud, (uint8_t)*c, 8);
        SdsMsg m;
        CHECK(parseSdsData(buildSdsData(7, ud, 0x8A), m) && m.text == "bye" && m.partRef == (0x10000 | 0x1234) && m.partSeq == 2, "16-bit reference '%s'", m.text.c_str());
    }
    // #973: concatenated SDS (PID 0x8C with SDS-TL, 0x0C without, clause 29.5.14): a 7-bit text in three parts with an extended reference,
    // a LIP position in two parts; part 1 shows the start of the text
    {
        const std::string txt = "Fire alarm at depot 3, all units respond";
        Bits ud;
        putBits(ud, 0, 8);
        for (uint8_t o : packSds7bit(txt)) putBits(ud, o, 8);
        const std::vector<Bits> parts = buildSdsConcat(2001234, true, 9, 300, 0x82, ud, 12);
        CHECK(parts.size() == 3, "three parts, got %zu", parts.size());
        SdsJoin j;
        SdsMsg whole;
        bool done = false;
        for (int i : {1, 0, 2}) {
            SdsMsg m;
            CHECK(parseSdsData(parts[(size_t)i], m) && m.partKind == 2 && m.partRef == 300 && m.partCount == 3 && m.partSeq == i + 1, "concat part %d", i + 1);
            if (i == 0) CHECK(m.innerPid == 0x82 && m.kind == "text" && txt.rfind(m.text, 0) == 0 && m.text.size() >= 10, "part 1 starts the text: '%s'", m.text.c_str());
            done = j.add(m, 9000, 1, whole);
        }
        CHECK(done && whole.kind == "text" && whole.text == txt && whole.pid == 0x82, "concatenated 7-bit text '%s'", whole.text.c_str());
        const Bits lip = buildLipShort(51.5, -0.125, 2, 20, 4, 0, 3);
        const std::vector<Bits> lp = buildSdsConcat(77, false, 0, 4, 0x0A, lip, 5);
        CHECK(lp.size() == 2, "LIP in two parts");
        SdsMsg a, b;
        CHECK(parseSdsData(lp[0], a) && parseSdsData(lp[1], b) && a.partKind == 2 && b.partSeq == 2, "LIP parts");
        CHECK(!j.add(a, 1, 2, whole) && j.add(b, 1, 2, whole) && whole.kind == "location" && whole.hasPos && std::abs(whole.lat - 51.5) < 1e-4, "joined LIP");
    }
    return testSummary("test_tetra_sdstext");
}
