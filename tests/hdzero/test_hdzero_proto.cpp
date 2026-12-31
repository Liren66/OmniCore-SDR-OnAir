// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero: the tables against the rules they are described by, the data link, and the test signal of all six modes taken apart again symbol by symbol by a
// plain demodulator that knows the timing and the carrier.
#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/dsp/viterbi27_block.h"
#include "../common/test_util.h"
#include <cmath>
#include <set>
#include <string>
using namespace dect2;
using namespace dect2::hdzero;

static void tables() {
    const Plan& p = plan();
    const auto neg = [](const float* s, int c) { return s[c] < 0 ? 1 : 0; };
    std::string pilots, bits[4];
    bool ok = true, okFill = true, okSync = true, okScr = true;
    for (int c = 0; c < 11; c++) pilots += (char)('0' + neg(p.pilotSign, c));
    CHECK(pilots == "01010110001", "pilot signs begin with %s", pilots.c_str());
    for (int c = 11; c < kCarriers; c++) ok &= (neg(p.pilotSign, c) + neg(p.pilotSign, c - 2) + neg(p.pilotSign, c - 11)) % 2 == 0;
    unsigned f = 0, s = 0;
    for (int c = 0; c < 22; c++) { f |= (unsigned)neg(p.fill, c) << c; s |= (unsigned)neg(p.sync, c) << c; }
    CHECK(f == 0x2F0A15 && s == 0x102264, "fill 0x%X, sync 0x%X", f, s);
    for (int c = 22; c < kCarriers; c++) {
        okFill &= (neg(p.fill, c) + neg(p.fill, c - 4) + neg(p.fill, c - 22)) % 2 == 0;
        okSync &= (neg(p.sync, c) + neg(p.sync, c - 4) + neg(p.sync, c - 22)) % 2 == 0;
    }
    for (int n = 32; n < kMaxCells; n++) okScr &= (p.scramble[n] ^ p.scramble[n - 18] ^ p.scramble[n - 25] ^ p.scramble[n - 29] ^ p.scramble[n - 32]) == 15;
    CHECK(ok && okFill && okSync && okScr, "recurrence: pilots %d, fill %d, sync %d, scrambler %d", ok, okFill, okSync, okScr);
    for (int j = 0; j < 4; j++) for (int n = 0; n < 32; n++) bits[j] += (char)('0' + (p.scramble[n] >> j & 1));
    CHECK(bits[0] == "11010111101000100110000000011101" && bits[1] == "01110110110010101110101101110010" && bits[2] == "00011110000100111111101001000110" &&
              bits[3] == "00010101001111000010111100010110", "the scrambler's first 32 values");
    for (int ph = 0; ph < 4; ph++) {
        CHECK(p.cells[ph].size() == (ph == 3 ? 824u : 823u), "phase %d has %zu cells", ph, p.cells[ph].size());
        CHECK(p.cells[ph].front() < kCarriers - 1 && p.cells[ph].front() > p.cells[ph].back(), "phase %d: order", ph);
    }
    // 889 carriers less 15 in the middle, 111 on the comb of the scattered pilots and the 20 continual pilots that are not on that comb
    CHECK(p.always.size() == 743, "%zu carriers are always cells", p.always.size());
    for (const Mode& m : kModes) CHECK(modeOfStatus(m.status) == &m && modeOf(m.id) == &m, "%s", m.name);
}

static void link() {
    // every single payload bit has its own place, and only place 0 has the inverted sync word
    std::set<int> places;
    const uint8_t zero[15] = {};
    const auto base = dataBlock(3, zero);
    for (int q = 0; q < 120; q++) {
        uint8_t v[15] = {};
        v[q / 8] = (uint8_t)(0x80 >> (q % 8));
        const auto b = dataBlock(3, v);
        for (int i = 0; i < 128; i++) if ((b[(size_t)i / 8] ^ base[(size_t)i / 8]) >> (7 - i % 8) & 1) places.insert(i);
    }
    CHECK(places.size() == 120 && *places.begin() == 8, "%zu places", places.size());
    for (int i = 0; i < 8; i++) CHECK((idleBlock(i)[0] & 0x3F) == (i ? 0x27 : 0x18), "sync word of place %d", i);
    CHECK((packetBytes({0x01, {}}) == std::vector<uint8_t>{0x56, 0x80, 0x01, 0x00, 0xD7, packetBytes({0x01, {}}).back()}), "exclusive-or check");
    for (int cols : {30, 50, 53}) {
        TextRow r, back;
        r.row = 7; r.gridKind = 1; r.columns = cols; r.chars.assign((size_t)cols, -1);
        for (int c = 3; c < cols; c += c % 5 ? 1 : 3) r.chars[(size_t)c] = 0x20 + c + (c % 3 ? 0 : 256);
        r.chars[(size_t)cols - 1] = 0x41;
        CHECK(parseTextRow(textPacket(r), back) && back.columns == cols && back.chars == r.chars && back.row == 7 && back.gridKind == 1, "text row of %d columns came back with %d", cols, back.columns);
    }
}

static uint32_t mix(uint32_t x) { x ^= x >> 16; x *= 0x7feb352d; x ^= x >> 15; x *= 0x846ca68b; return x ^ x >> 16; }
static uint8_t cellOf(uint64_t pic, size_t i) { return (uint8_t)(mix((uint32_t)(pic * 1000003 + i)) >> 13 & 15); }

static void signal(const Mode& m, double ratio, bool swap) {
    GenConfig g;
    g.mode = m.id; g.rateHz = m.narrow ? kNarrowRate : kWideRate; g.levelRatio = ratio; g.centreCarriers = 1; g.swapIq = swap;
    Generator gen(g, [](uint64_t pic, std::vector<uint8_t>& c) { for (size_t i = 0; i < c.size(); i++) c[i] = cellOf(pic, i); });
    Status st;
    st.format = m.status; st.controller = "BTFL"; st.aspect = 169; st.temperatureLevel = 5; st.version = {1, 2, 3};
    TextRow row;
    row.row = 4; row.columns = 50; row.chars.assign(50, -1);
    for (int c = 10; c < 20; c++) row.chars[(size_t)c] = 'A' + c;
    gen.queue(statusPacket(st));
    gen.queue(textPacket(row));
    std::vector<cf32> x;
    std::vector<size_t> starts;
    const int frames = m.longEvery + 2;
    for (int i = 0; i < frames; i++) { starts.push_back(x.size() / kSymbol); gen.next(x); }
    CHECK(x.size() / kSymbol == (size_t)(frames * m.frameSymbols + 1), "%s: %zu symbols", m.name, x.size() / kSymbol);
    double power = 0;
    for (const cf32& v : x) power += std::norm(v);
    CHECK(std::fabs(power / (double)x.size() - 1) < 0.1, "%s: power %.3f", m.name, power / (double)x.size());

    const Plan& p = plan();
    Fft fft(kFft);
    std::vector<uint8_t> cells, bits;
    std::vector<int8_t> soft;
    std::vector<size_t> syncs;
    size_t wrong = 0, compared = 0, pilotsWrong = 0;
    int pictures = 0;
    for (size_t s = 0; s < x.size() / kSymbol; s++) {
        cf32 v[kFft];
        for (int i = 0; i < kFft; i++) { const cf32 a = x[s * kSymbol + kGuard + (size_t)i]; v[i] = swap ? cf32(a.imag(), a.real()) : a; }
        fft.forward(v);
        // one carrier too high; its phase at the start of the useful part of symbol s is known
        const cf32 turn = std::polar(1.f / 30.f / kFft, (float)(-2 * M_PI * std::fmod((double)(s * kSymbol + kGuard) / kFft, 1.0)));
        const auto at = [&](int c) { return v[(c - kEdge + 1 + kFft) % kFft] * turn; };
        const int ph = (int)((4 - s % 4) % 4);
        float ref = 0;
        for (int c : p.pilots[ph]) { const float a = at(c).real() * p.pilotSign[c]; if (a <= 0) pilotsWrong++; ref += a; }
        ref /= (float)p.pilots[ph].size() * kPilotLevel;   // the level of a cell of power 1
        float fill = 0, sync = 0;
        for (int c : p.always) { fill += at(c).real() / ref * p.fill[c]; sync += at(c).real() / ref * p.sync[c]; }
        for (int k : kLinkCarriers) { const cf32 a = at(k + kEdge); soft.push_back(a.real() > 0 ? 14 : -14); soft.push_back(a.imag() > 0 ? 14 : -14); }
        if (sync > 700) {   // the picture before ends here
            if (!syncs.empty()) {
                const uint64_t pic = syncs.size() - 1;
                const size_t want = (size_t)gen.cellsSent(pic);
                CHECK(cells.size() >= want, "%s: picture %d has %zu cells of %zu", m.name, (int)pic, cells.size(), want);
                for (size_t i = 0; i < std::min(want, cells.size()); i++) { compared++; wrong += cells[i] != cellOf(pic, i); }
                pictures++;
            }
            syncs.push_back(s);
            cells.clear();
        } else if (fill < 700) {
            const float mid = (float)((1 + ratio) / 2 / std::sqrt(1 + ratio * ratio));
            int n = 0;
            for (int c : p.cells[ph]) {
                const cf32 a = at(c) / ref;
                cells.push_back((uint8_t)(((a.real() > 0) | (a.imag() > 0) << 1 | (std::fabs(a.real()) > mid) << 2 | (std::fabs(a.imag()) > mid) << 3) ^ p.scramble[n++]));
            }
        }
    }
    bool startsRight = syncs.size() == starts.size();
    for (size_t i = 0; startsRight && i < syncs.size(); i++) startsRight = syncs[i] == starts[i] + 3;
    CHECK(startsRight && pictures == frames - 1, "%s: %zu frame starts", m.name, syncs.size());
    CHECK(wrong == 0 && compared > 0 && pilotsWrong == 0, "%s ratio %.0f: %zu of %zu cells and %zu pilots wrong", m.name, ratio, wrong, compared, pilotsWrong);

    // the data link, as sent and with all bits the other way round
    for (int inv = 0; inv < 2; inv++) {
        std::vector<int8_t> q = soft;
        if (inv) for (int8_t& v : q) v = (int8_t)-v;
        dsp::BlockViterbi27 vit;
        std::vector<uint64_t> words;
        vit.push(q.data(), q.size() / 2, words);
        bits.clear();
        for (uint64_t w : words) for (int b = 63; b >= 0; b--) bits.push_back((uint8_t)(w >> b & 1));
        LinkDeframer d;
        std::vector<Packet> got;
        for (size_t i = 0; i < bits.size(); i += 37) d.push(&bits[i], std::min<size_t>(37, bits.size() - i), got);
        Status s2;
        TextRow r2;
        const bool fine = got.size() == 2 && parseStatus(got[0], s2) && parseTextRow(got[1], r2);
        CHECK(fine && s2.format == m.status && s2.controller == "BTFL" && s2.aspect == 169 && s2.version == st.version && r2.chars == row.chars && d.badPackets() == 0, "%s: %zu packets (inverted %d)", m.name,
              got.size(), inv);
    }
}

int main() {
    tables();
    link();
    for (const Mode& m : kModes) for (double ratio : {2.0, 3.0}) signal(m, ratio, ratio == 3);
    GenConfig g;   // other rates: the length is right
    g.rateHz = 20e6; g.mode = ModeId::P540x60; g.snrDb = 20; g.echoDb = -6; g.clockPpm = 40; g.offsetHz = 150e3;
    Generator gen(g, [](uint64_t, std::vector<uint8_t>&) {});
    std::vector<cf32> x;
    for (int i = 0; i < 6; i++) gen.next(x);
    CHECK(std::fabs((double)x.size() - (6 * 268 + 2) * 1056 * 20.0 / 17) < 200, "%zu samples at 20 Msps", x.size());
    return testSummary("hdzero proto");
}
