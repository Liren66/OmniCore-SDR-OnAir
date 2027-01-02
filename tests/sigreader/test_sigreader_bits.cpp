// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the bits: texts in every alphabet with polarity, bit order and place unknown, HDLC, the frame length, and nothing
// out of coin tosses, idle patterns and repeated frames.
#include "dect2/sigreader/sigreader_bits.h"
#include "dect2/common/crc.h"
#include "../common/test_util.h"
#include <random>
using namespace dect2::sigreader;

static std::mt19937 rng(59);
static const char* kText = "THE STATION SENDS ITS REPORT EVERY HOUR. WIND FROM THE NORTH WEST 15 KNOTS, SEA 2 METRES, VISIBILITY GOOD. "
                           "ALL SHIPS NEAR THE COAST SHOULD KEEP A WATCH ON THIS CHANNEL UNTIL 1800 AND ANSWER WHEN CALLED BY NAME.";
static const char* kRus = "ПРОГНОЗ ПОГОДЫ НА ЗАВТРА ПО РАЙОНУ МОРЯ. ВЕТЕР СЕВЕРНЫЙ 15 МЕТРОВ, ВОЛНЕНИЕ ДО 2 МЕТРОВ, ВИДИМОСТЬ ХОРОШАЯ. "
                          "ВСЕМ СУДАМ СЛЕДИТЬ ЗА СООБЩЕНИЯМИ СТАНЦИИ И ОТВЕЧАТЬ НА ВЫЗОВ ПО РАСПИСАНИЮ ДО ВЕЧЕРА";

struct Case { Alphabet a; bool ss; Parity p; bool twice; const char* text; };
static Bits noise(size_t n) { Bits b(n); for (auto& v : b) v = rng() & 1; return b; }

static Bits send(const Case& c, bool inv, bool lsb, size_t before) {
    const int n = wordBits(c.a);
    std::vector<uint32_t> w = encodeWords(c.text, c.a);
    if (c.twice) {   // ITU-R M.476: the repetition follows after four other characters
        std::vector<uint32_t> q(2 * w.size() + 5, 0x0F);
        for (size_t i = 0; i < w.size(); i++) q[2 * i] = q[2 * i + 5] = w[i];
        w = q;
    }
    Bits b(c.ss ? 20 : 0, 1);   // a start-stop line rests at the level of the stop bit
    for (uint32_t v : w) {
        if (c.ss) b.push_back(0);
        int par = c.p == Parity::Odd;
        for (int i = 0; i < n; i++) { b.push_back((v >> (lsb ? i : n - 1 - i)) & 1); par ^= b.back(); }
        if (c.p != Parity::None) b.push_back((uint8_t)par);
        if (c.ss) b.push_back(1);
    }
    for (auto& v : b) v ^= (uint8_t)inv;
    Bits out = noise(before), tail = noise(300);
    out.insert(out.end(), b.begin(), b.end());
    out.insert(out.end(), tail.begin(), tail.end());
    return out;
}

// share of the characters of the text that came out, in order (longest common subsequence)
static double got(const std::string& want, const std::string& have) {
    std::vector<int> row(have.size() + 1);
    for (char c : want) for (size_t j = 0, d = 0; j < have.size(); j++) { const int up = row[j + 1]; row[j + 1] = c == have[j] ? (int)d + 1 : std::max(up, row[j]); d = (size_t)up; }
    return (double)row.back() / (double)want.size();
}

int main() {
    // published words: ITU-T F.1 (first bit lowest), CCITT No. 3 as printed, MTK-2
    CHECK((encodeWords("E", Alphabet::Ita2) == std::vector<uint32_t>{31, 1}), "ITA2 E");
    CHECK((encodeWords("Y6", Alphabet::Ita2) == std::vector<uint32_t>{31, 21, 27, 21}), "ITA2 figures");
    CHECK((encodeWords("ЖЮA", Alphabet::Mtk2) == std::vector<uint32_t>{0, 30, 27, 11, 31, 3}), "MTK-2 cases");
    CHECK((encodeWords("DS", Alphabet::Ita3) == std::vector<uint32_t>{0x38, 0x1C, 0x2A}), "ITA3");
    for (uint32_t w : encodeWords("ABCDEFGHIJKLMNOPQRSTUVWXYZ 1\r\n", Alphabet::Ita3)) CHECK(__builtin_popcount(w) == 3, "ITA3 word %u", w);

    const Case cases[] = {{Alphabet::Ita2, true, Parity::None, false, kText}, {Alphabet::Ita2, false, Parity::None, false, kText},
        {Alphabet::Mtk2, true, Parity::None, false, kRus}, {Alphabet::Mtk2, false, Parity::None, false, kRus},
        {Alphabet::Ita3, false, Parity::None, false, kText}, {Alphabet::Ccir476, false, Parity::None, false, kText}, {Alphabet::Ccir476, false, Parity::None, true, kText},
        {Alphabet::Ascii7, true, Parity::None, false, kText}, {Alphabet::Ascii7, true, Parity::Even, false, kText}, {Alphabet::Ascii7, true, Parity::Odd, false, kText},
        {Alphabet::Ascii7, false, Parity::None, false, kText}, {Alphabet::Ascii8, true, Parity::None, false, kText}, {Alphabet::Ascii8, false, Parity::None, false, kText}};
    for (double ber : {0.0, 0.01}) for (const Case& c : cases) {
        int ok = 0; double worst = 1;
        const int runs = 40;
        std::string last;
        for (int k = 0; k < runs; k++) {
            Bits b = send(c, k & 1, !(k & 2), 100 + rng() % 200);
            if (ber > 0) for (auto& v : b) v ^= rng() < ber * 4294967296.0;
            BitReader r;
            for (size_t i = 0; i < b.size(); i += 77) r.push(&b[i], std::min<size_t>(77, b.size() - i));
            const auto t = r.texts();
            if (t.empty()) { worst = 0; continue; }
            const double g = got(c.text, t[0].text);
            worst = std::min(worst, g);
            const bool same = t[0].alphabet == c.a && t[0].startStop == c.ss && t[0].twice == c.twice && t[0].parity == c.p
                           && t[0].inverted == bool(k & 1) && t[0].lsbFirst == !(k & 2);
            if (same && g > (ber > 0 ? .8 : .97)) ok++; else last = t[0].how();
        }
        printf("%-14s %s%s%s errors %.0f %%: %d of %d, worst %.2f %s\n", alphabetName(c.a), c.ss ? "start-stop " : "", c.twice ? "twice " : "",
               c.p == Parity::None ? "" : "parity", 100 * ber, ok, runs, worst, last.c_str());
        // 1 wrong bit in 100: a wrong shift word can leave a teleprinter in figures for a while, so 36 of 40
        CHECK(ok >= (ber > 0 ? 36 : 40), "%s", alphabetName(c.a));
    }

    // HDLC with stuffing, plain, inverted and NRZI, 3 frames
    for (int v = 0; v < 3; v++) {
        Bits b = noise(333);
        std::vector<std::vector<uint8_t>> sent;
        for (int f = 0; f < 3; f++) {
            std::vector<uint8_t> d(20 + rng() % 40);
            for (auto& x : d) x = rng() % 3 ? (uint8_t)rng() : 0xFF;
            sent.push_back(d);
            const uint16_t c = dect2::crc::crc16X25(d.data(), d.size());
            d.push_back((uint8_t)c); d.push_back((uint8_t)(c >> 8));
            for (int i : {0, 1, 1, 1, 1, 1, 1, 0}) b.push_back((uint8_t)i);
            int ones = 0;
            for (uint8_t x : d) for (int i = 0; i < 8; i++) { const int q = (x >> i) & 1; b.push_back((uint8_t)q); ones = q ? ones + 1 : 0; if (ones == 5) { b.push_back(0); ones = 0; } }
        }
        for (int i : {0, 1, 1, 1, 1, 1, 1, 0}) b.push_back((uint8_t)i);
        if (v == 1) for (auto& x : b) x ^= 1;
        if (v == 2) { int s = 0; for (auto& x : b) { if (!x) s ^= 1; x = (uint8_t)s; } }
        BitReader r;
        r.push(b.data(), b.size());
        CHECK(r.frames().size() == 3, "HDLC %d: %zu frames", v, r.frames().size());
        for (size_t i = 0; i < r.frames().size() && i < 3; i++) CHECK(r.frames()[i].data == sent[i], "HDLC %d frame %zu", v, i);
    }

    // frame lengths, 2 % wrong bits: the whole frame repeats, or only a sync word of 24 bits in a frame of 480
    int right = 0, all = 0;
    for (int len : {20, 21, 32, 63, 128, 255, 480, 511, 1000, 1024, 2047, 3000, 3999, 4000}) for (int k = 0; k < 40; k++, all++) {
        const Bits f = noise((size_t)len);
        Bits b((size_t)std::max(1000, 5 * len));
        for (size_t i = 0; i < b.size(); i++) b[i] = f[i % f.size()] ^ (rng() % 50 == 0);
        const Repeat q = findRepeat(b);
        bool shorter = false;   // a short random frame can itself be made of equal halves
        for (int l = 16; l < len; l++) if (len % l == 0) { shorter = true; for (int i = l; i < len; i++) shorter &= f[(size_t)i] == f[(size_t)(i - l)]; if (shorter) break; }
        if (q.length == len || shorter) right++; else printf("length %d read as %d\n", len, q.length);
    }
    CHECK(right == all, "frame lengths: %d of %d", right, all);
    int sync = 0;
    for (int k = 0; k < 40; k++) {
        const Bits f = noise(24);
        Bits b = noise(480 * 100);
        for (size_t i = 0; i < b.size(); i++) if (i % 480 < 24) b[i] = f[i % 480] ^ (rng() % 50 == 0);
        const Repeat q = findRepeat(b);
        sync += q.length == 480 && q.fixedBits >= 24;
    }
    CHECK(sync >= 38, "sync word alone: %d of 40", sync);

    // nothing: ten minutes of coin tosses at 9600 Bd, biased ones, idle patterns, a random frame over and over
    size_t texts = 0, frames = 0, repeats = 0;
    BitReader r;
    for (int k = 0; k < 90; k++) { const Bits b = noise(64000); r.push(b.data(), b.size()); repeats += findRepeat(b).length > 0; }
    texts = r.texts().size(); frames = r.frames().size();
    for (const auto& t : r.texts()) printf("from noise: %s, %.0f: %s\n", t.how().c_str(), t.score, t.text.c_str());
    CHECK(texts == 0 && frames == 0 && repeats == 0, "coin tosses gave %zu texts, %zu frames, %zu repeats", texts, frames, repeats);
    for (int k = 0; k < 40; k++) {
        const Bits f = noise(k < 20 ? 2 + (size_t)k : 200);
        Bits b(200000);
        for (size_t i = 0; i < b.size(); i++) b[i] = f[i % f.size()] ^ (rng() % 200 == 0);
        BitReader q;
        q.push(b.data(), b.size());
        for (const auto& t : q.texts()) CHECK(false, "pattern of %zu bits: %s, %.0f: %.60s", f.size(), t.how().c_str(), t.score, t.text.c_str());
    }
    return testSummary("sigreader bits");
}
