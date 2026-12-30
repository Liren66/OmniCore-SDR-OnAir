// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// dPMR as published (ETSI TS 102 658 V2.6.1, the same in TS 102 490 V1.7.1): the signal is built here bit by bit from the clauses and tables,
// without the encoders of dpmr_proto.cpp, and must decode. The coding OnAir used before must decode too, also mixed with it on one channel.
#include "dect2/dpmr/dpmr_gen.h"
#include "dect2/dpmr/dpmr_proto.h"
#include "dect2/dpmr/dpmr_rx.h"
#include "dect2/dpmr/dpmr_tel.h"
#include <cmath>
#include <cstring>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {
using Bits = std::vector<uint8_t>;
void put(Bits& b, uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((v >> i) & 1); }
void hex(Bits& b, const char* h) { for (; *h; h++) if (*h != ' ') put(b, (uint32_t)std::stoi(std::string(1, *h), nullptr, 16), 4); }
void add(Bits& b, const Bits& x) { b.insert(b.end(), x.begin(), x.end()); }

// clause 7.1: the CRC as a polynomial division, highest power first ("10001001" is X7 + X3 + 1)
void crc(Bits& b, const char* poly) {
    const size_t n = b.size(), deg = strlen(poly) - 1;
    Bits r = b;
    r.resize(n + deg, 0);
    for (size_t i = 0; i < n; i++) if (r[i]) for (size_t k = 0; k <= deg; k++) r[i + k] ^= poly[k] == '1';
    b.insert(b.end(), r.begin() + (long)n, r.end());
}
const char* const kCrc7 = "10001001";
const char* const kCrc8 = "100000111";
// table 7.2, the parity columns C3 C2 C1 C0 of the rows X7 to 1
const char* const kParity[8] = {"1110", "0111", "1010", "0101", "1011", "1100", "0110", "0011"};
Bits hamming(const Bits& in) {
    Bits out;
    for (size_t w = 0; w < in.size(); w += 8) {
        uint8_t c[4] = {};
        for (size_t i = 0; i < 8; i++) { out.push_back(in[w + i]); for (int k = 0; k < 4; k++) c[k] ^= in[w + i] & (kParity[i][k] == '1'); }
        out.insert(out.end(), c, c + 4);
    }
    return out;
}
// tables 7.3 and 7.4: written in columns of 12, read in rows
Bits interleave(const Bits& in) {
    Bits out;
    const size_t cols = in.size() / 12;
    for (size_t r = 0; r < 12; r++) for (size_t c = 0; c < cols; c++) out.push_back(in[12 * c + r]);
    return out;
}
// figure 7.1: stages S9 to S1, the output is S1, S9 takes S5 + S1
Bits scramble(Bits b) {
    int s[10];
    for (int& x : s) x = 1;
    for (uint8_t& x : b) { x ^= (uint8_t)s[1]; const int f = s[5] ^ s[1]; for (int i = 1; i < 9; i++) s[i] = s[i + 1]; s[9] = f; }
    return b;
}

struct Call {
    uint32_t called, own;
    int m = 0, v = 0, f = 1, ep = 0;
    int mt = 0, mi = 0;
    const char* cc = "57 5F 77";     // table 6.1
    int superframes = 5;
    bool header = true, end = true;
    int et = 0, stat = 0;
    std::string data;                // type 2 data
};
Bits voiceBits(uint32_t fn) { uint8_t v[72]; dpmrKnownVoice(fn, v); return Bits(v, v + 72); }

Bits build(const Call& c) {
    Bits b;
    hex(b, "5F 5F 5F 5F 5F 5F 5F 5F 5F");   // 6.1.6
    if (c.header) {                          // table 5.2 (TS 102 490), 5.4 (TS 102 658), clause 7.6
        Bits h;
        put(h, (uint32_t)c.mt, 4); put(h, c.called, 24); put(h, c.own, 24); put(h, (uint32_t)c.m, 3); put(h, (uint32_t)c.v, 2);
        put(h, (uint32_t)c.f, 2); put(h, (uint32_t)c.ep, 1); put(h, 0, 1); put(h, (uint32_t)c.mi, 11);
        crc(h, kCrc8);
        const Bits air = scramble(interleave(hamming(h)));
        hex(b, "57 FF 5F 75 D5 77"); add(b, air); hex(b, c.cc); add(b, air);
    }
    for (int fr = 0; fr < 4 * c.superframes; fr++) {   // tables 5.5 to 5.8, clauses 7.5 and 11.2
        const int fn = fr % 4;
        hex(b, fn % 2 ? c.cc : "5F F7 7D");
        Bits k;
        put(k, (uint32_t)fn, 2);
        put(k, (fn < 2 ? c.called : c.own) >> (fn % 2 ? 0 : 12) & 0xFFF, 12);
        put(k, (uint32_t)c.m, 3); put(k, (uint32_t)c.v, 2); put(k, (uint32_t)c.f, 2); put(k, (uint32_t)c.ep, 1); put(k, 0, 1);
        if (c.data.empty()) {
            put(k, 0, 18); crc(k, kCrc7);
            add(b, scramble(interleave(hamming(k))));
            for (int v = 0; v < 4; v++) add(b, voiceBits((uint32_t)(4 * fr + v)));   // appended after the scrambler
            continue;
        }
        const size_t at = (size_t)(20 * fr), n = at < c.data.size() ? std::min<size_t>(20, c.data.size() - at) : 0;
        put(k, 0, 5); put(k, n ? 3 : 0, 2); put(k, 2, 4); put(k, at + 20 >= c.data.size(), 1); put(k, (uint32_t)n, 6);   // 5.5.29.2
        crc(k, kCrc7);
        Bits run = interleave(hamming(k));
        for (size_t q = 0; q < 4; q++) {     // 11.3: 5 bytes, a null bit, CRC-7
            Bits d;
            for (size_t i = 0; i < 5; i++) put(d, 5 * q + i < n ? (uint8_t)c.data[at + 5 * q + i] : 0, 8);
            put(d, 0, 1); crc(d, kCrc7);
            add(run, interleave(hamming(d)));
        }
        add(b, scramble(run));               // one run over the CCH and the four blocks
    }
    if (c.end) {                             // table 5.44, clause 7.7
        Bits e;
        put(e, (uint32_t)c.et, 2); put(e, 0, 2); put(e, 0, 4); put(e, (uint32_t)c.stat, 5); put(e, 0, 4);
        crc(e, kCrc7);
        Bits h = hamming(e), two = h;
        add(two, h);
        hex(b, "7D DF F5"); add(b, scramble(two));
    }
    return b;
}
std::vector<int> symbols(const Bits& b) {
    std::vector<int> s;
    for (size_t i = 0; i + 1 < b.size(); i += 2) s.push_back(b[i] ? (b[i + 1] ? -3 : -1) : (b[i + 1] ? 3 : 1));
    return s;
}

// 2400 symbols/s, raised cosine (0.2), +-1050 Hz on the outer levels; carrier to noise in 6.25 kHz
constexpr double kRate = 240000;
constexpr int kSps = 100;
std::vector<cf32> modulate(const std::vector<int>& s, double snrDb, double cfo, uint32_t seed) {
    std::vector<float> h(16 * kSps + 1);
    for (int i = 0; i < (int)h.size(); i++) {
        const double t = (double)(i - 8 * kSps) / kSps, x = M_PI * t, d = 1 - 0.16 * t * t;
        h[(size_t)i] = (float)((t == 0 ? 1 : std::sin(x) / x) * (std::fabs(d) < 1e-9 ? M_PI / 4 : std::cos(0.2 * x) / d));
    }
    const size_t lead = (size_t)(0.3 * kRate), body = (s.size() + 1) * kSps;
    std::vector<float> f(body, 0.f);
    for (size_t k = 0; k < s.size(); k++)
        for (int i = 0; i < (int)h.size(); i++) { const int64_t p = (int64_t)k * kSps + kSps / 2 + i - 8 * kSps; if (p >= 0 && p < (int64_t)body) f[(size_t)p] += 350.f * (float)s[k] * h[(size_t)i]; }
    std::mt19937 rng(seed);
    std::normal_distribution<float> g(0, (float)(0.1 * std::sqrt(std::pow(10, -snrDb / 10) * kRate / 6250 / 2)));
    std::vector<cf32> out(2 * lead + body);
    double ph = 0;
    for (size_t i = 0; i < out.size(); i++) {
        cf32 z(g(rng), g(rng));
        if (i >= lead && i < lead + body) { ph += 2 * M_PI * (f[i - lead] + cfo) / kRate; z += cf32((float)(0.1 * std::cos(ph)), (float)(0.1 * std::sin(ph))); }
        out[i] = z;
    }
    return out;
}

struct Result { DpmrTelemetry t; int voiceOk = 0, voice = 0; };
struct Rx {
    DpmrReceiver rx;
    Result r;
    Rx() {
        rx.setSilent(true); rx.configure(kRate); rx.setChannel(dpmr::pmr446Mhz(1));
        rx.setVoiceTap([this](const uint8_t b[72]) {
            r.voice++;
            for (uint32_t n = 0; n < 200; n++) { uint8_t w[72]; dpmrKnownVoice(n, w); if (!memcmp(w, b, 72)) { r.voiceOk++; return; } }
        });
    }
    void feed(const std::vector<cf32>& x) { for (size_t i = 0; i < x.size(); i += 12000) rx.feed(x.data() + i, std::min<size_t>(12000, x.size() - i)); }
    Result& done() { rx.telemetry(r.t, 0); return r; }
};
Result run(const Call& c, double snr = 30, double cfo = 0) { Rx x; x.feed(modulate(symbols(build(c)), snr, cfo, 5)); return x.done(); }
Result run(const DpmrGenTx& tx, double snr = 30) {
    std::vector<int8_t> s;
    dpmrTxSymbols(tx, s);
    Rx x; x.feed(modulate(std::vector<int>(s.begin(), s.end()), snr, 0, 5)); return x.done();
}
const DpmrCall* last(const Result& r, int kind) { for (const auto& c : r.t.log) if (c.kind == kind) return &c; return nullptr; }
} // namespace

int main() {
    // the numbers of table A.2: 1234567, the group 012345* and the radio 0123460
    const uint32_t own = 0x1B91FD, group = 0x02C00A, single = 0x02C00B;
    {   // a group call, at a fair and at a weak level, and off frequency
        Call c{group, own}; c.cc = "F5 DD 5F"; c.ep = 1;   // channel code 54
        struct { double snr, cfo; } at[] = {{30, 0}, {14, 0}, {20, 900}};
        for (auto a : at) {
            const Result r = run(c, a.snr, a.cfo);
            const DpmrCall* v = last(r, 0);
            printf("  group call %2.0f dB %+4.0f Hz: header %llu, CCH %llu/%llu, end %llu, voice %d of %d\n", a.snr, a.cfo, (unsigned long long)r.t.hdrOk, (unsigned long long)r.t.cchOk,
                   (unsigned long long)(r.t.cchOk + r.t.cchBad), (unsigned long long)r.t.endOk, r.voiceOk, r.voice);
            CHECK(r.t.hdrOk == 1 && r.t.cchOk >= 19 && r.t.endOk == 1, "header, CCH and end frame at %.0f dB", a.snr);
            CHECK(v && v->src == own && v->dst == group && v->cc == 54 && v->emergency && v->endSeen && !v->lateEntry, "group call fields at %.0f dB", a.snr);
            CHECK(v && v->callType == dpmr::kGroup, "the called number has a wildcard: a group (got %s)", v ? dpmr::callTypeName(v->callType) : "no call");
            CHECK(r.voiceOk >= (a.snr >= 20 ? 78 : 60), "%d of 80 voice frames unharmed at %.0f dB", r.voiceOk, a.snr);
        }
    }
    {   // joined late: no header, all from the CCH
        Call c{group, own}; c.header = false; c.cc = "7D DD F7";
        const Result r = run(c);
        const DpmrCall* v = last(r, 0);
        CHECK(v && v->lateEntry && v->src == own && v->dst == group && v->cc == 30 && v->callType == dpmr::kGroup && v->endSeen, "late entry");
        CHECK(r.voiceOk >= 74, "late entry: %d voice frames", r.voiceOk);
    }
    {   // a plain number may be a radio or a group: "peer to peer"; F = 00 calls everybody. The version field is not the call type
        Call c{single, own}; c.v = 3;
        Result r = run(c);
        CHECK(last(r, 0) && last(r, 0)->dst == single && last(r, 0)->callType == dpmr::kPeer && r.t.cchVersion == 3, "peer to peer call");
        c.f = 0; c.v = 0;
        r = run(c);
        CHECK(last(r, 0) && last(r, 0)->callType == dpmr::kAllCall, "all call");
    }
    {   // a status message (table 5.25): the code is in the end frame
        Call c{single, own}; c.superframes = 0; c.m = 3; c.mi = 0x100; c.et = 1; c.stat = 17;
        Result r = run(c);
        CHECK(last(r, 1) && last(r, 1)->text == "status 17" && last(r, 1)->src == own && last(r, 1)->dst == single, "status delivery");
        c.mt = 7; c.m = 0; c.mi = 0; c.stat = 30;
        r = run(c);
        CHECK(last(r, 1) && last(r, 1)->text == "status 30", "status response");
    }
    {   // type 2 data
        Call c{single, own}; c.superframes = 1; c.m = 3; c.mi = 0x120; c.data = "TYPE 2 DATA AS IN CLAUSE 11.3";
        const Result r = run(c);
        const DpmrCall* d = last(r, 2);
        CHECK(d && d->text == c.data && d->src == own && d->dst == single, "type 2 data '%s'", d ? d->text.c_str() : "");
    }
    {   // the generator sends the same bits (after the preamble), the message in type 2 data too
        DpmrGenTx tx; tx.called = group; tx.own = own; tx.cc = 54; tx.durSec = 1.6; tx.emergency = true;
        Call c{group, own}; c.cc = "F5 DD 5F"; c.ep = 1;
        for (int k = 0; k < 2; k++) {
            if (k) { tx.kind = DpmrGenTx::Message; tx.text = c.data = "A MESSAGE FROM THE GENERATOR"; c.m = 3; c.mi = 0x120; c.superframes = 1; }
            std::vector<int8_t> g;
            dpmrTxSymbols(tx, g);
            const std::vector<int> w = symbols(build(c)), have(g.begin(), g.end());
            CHECK(have.size() == w.size() && std::equal(w.begin() + 36, w.end(), have.begin() + 36), "generator symbols, %s (%zu, %zu)", k ? "message" : "voice", have.size(), w.size());
        }
    }
    {   // the old form: each kind of transmission by itself, and in turn with the standard's on one channel
        std::vector<DpmrGenTx> sched = dpmrTestSchedule();
        for (DpmrGenTx& t : sched) t.form = dpmr::kFormOld;
        const Result g = run(sched[0]), s = run(sched[1]), m = run(sched[2]), p = run(sched[3]);
        CHECK(last(g, 0) && last(g, 0)->src == 1001 && last(g, 0)->dst == 200 && last(g, 0)->callType == dpmr::kGroup && last(g, 0)->endSeen && g.voiceOk == g.voice && g.voice == 96, "old form voice (%d of %d)", g.voiceOk, g.voice);
        CHECK(last(s, 1) && last(s, 1)->text == "status 17", "old form status");
        CHECK(last(m, 2) && last(m, 2)->text == "HELLO FROM DPMR PMR446 CHANNEL", "old form message");
        CHECK(last(p, 3) && last(p, 3)->text == "PACKET DATA", "old form packet data");
        Rx x;
        Call c{group, own};
        std::vector<int8_t> o;
        dpmrTxSymbols(sched[0], o);
        for (int k = 0; k < 2; k++) { x.feed(modulate(std::vector<int>(o.begin(), o.end()), 30, 0, 7)); x.feed(modulate(symbols(build(c)), 30, 0, 8)); }
        const Result& r = x.done();
        CHECK(r.t.log.size() == 4 && r.t.hdrOk == 4 && r.t.endOk == 4 && r.t.blocksBad == 0, "both forms in turn: %zu calls, %llu headers, %llu bad", r.t.log.size(), (unsigned long long)r.t.hdrOk, (unsigned long long)r.t.blocksBad);
    }
    for (int cc = 0; cc < 64; cc++) {   // the channel codes: each found with a symbol lost
        int s[12]; float v[12];
        dpmr::ccSymbols(cc, s, dpmr::kFormEtsi);
        for (int i = 0; i < 12; i++) v[i] = (float)s[i];
        v[cc % 12] = 0;
        CHECK(dpmr::ccDecode(v, nullptr, dpmr::kFormEtsi) == cc, "channel code %d", cc);
    }
    return testSummary("dpmr etsi");
}
