// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/atv/atv_vbi.h"
#include "dect2/common/diag.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace dect2 {

namespace {
constexpr double kTtxBitUs = 1.0 / 6.9375;
uint8_t ham84(int nib) {
    const int d1 = nib & 1, d2 = (nib >> 1) & 1, d3 = (nib >> 2) & 1, d4 = (nib >> 3) & 1;
    const int p1 = 1 ^ d1 ^ d3 ^ d4, p2 = 1 ^ d1 ^ d2 ^ d4, p3 = 1 ^ d1 ^ d2 ^ d3;
    const int p4 = 1 ^ p1 ^ d1 ^ p2 ^ d2 ^ p3 ^ d3 ^ d4;
    return (uint8_t)(p1 | d1 << 1 | p2 << 2 | d2 << 3 | p3 << 4 | d3 << 5 | p4 << 6 | d4 << 7);
}
uint8_t oddP(uint8_t c) { c &= 0x7F; int n = 0; for (int i = 0; i < 7; i++) n += (c >> i) & 1; return (uint8_t)(c | ((n & 1) ? 0 : 0x80)); }
int unham84(uint8_t b) {   // one wrong bit is corrected; -1: more
    for (int n = 0; n < 16; n++) { int d = 0; for (uint8_t x = (uint8_t)(b ^ ham84(n)); x; x &= (uint8_t)(x - 1)) d++; if (d <= 1) return n; }
    return -1;
}
int cgmsCrc(const uint8_t* bits) {   // x^6 + x + 1, started with ones, over the 14 data bits
    int c = 0x3F;
    for (int i = 0; i < 14; i++) { const int f = ((c >> 5) & 1) ^ bits[i]; c = (c << 1) & 0x3F; if (f) c ^= 0x03; }
    return c;
}
const char* const kVpsStart = "10101010101010101000101010011001";   // run-in and start code, elements of 0.2 us
const char* const kRunIn = "11111000111000111000111000111";    // run-in, 29 elements
const char* const kStart = "000111100011110000011111";          // start code, 24 elements
}

const char* atvWssAspectName(int b) {
    switch (b & 15) {
    case 0b0001: return "full format 4:3";
    case 0b1000: return "box 14:9 centre";
    case 0b0100: return "box 14:9 top";
    case 0b1101: return "box 16:9 centre";
    case 0b0010: return "box 16:9 top";
    case 0b1011: return "box wider than 16:9 centre";
    case 0b0111: return "full format 4:3 (shoot and protect 14:9)";
    case 0b1110: return "full format 16:9 (anamorphic)";
    default: return "not defined";
    }
}

std::vector<uint8_t> atvTtxPacketBits(int mag, int row, int page, const std::string& text) {
    std::vector<uint8_t> bytes = {ham84((mag & 7) | ((row & 1) << 3)), ham84((row >> 1) & 15)};
    if (row == 0) {
        bytes.push_back(ham84(page & 15)); bytes.push_back(ham84((page >> 4) & 15));
        for (int i = 0; i < 4; i++) bytes.push_back(ham84(0));
        bytes.push_back(ham84(0)); bytes.push_back(ham84(0));
        for (int i = 0; i < 32; i++) bytes.push_back(oddP(i < (int)text.size() ? (uint8_t)text[(size_t)i] : (uint8_t)' '));
    } else for (int i = 0; i < 40; i++) bytes.push_back(oddP(i < (int)text.size() ? (uint8_t)text[(size_t)i] : (uint8_t)' '));
    std::vector<uint8_t> b;
    for (int i = 0; i < 16; i++) b.push_back(i % 2 ? 0 : 1);
    for (char c : std::string("11100100")) b.push_back(c == '1');
    for (uint8_t v : bytes) for (int i = 0; i < 8; i++) b.push_back((v >> i) & 1);
    return b;
}

std::vector<uint8_t> atvWssElements(int a, int flags) {
    std::vector<uint8_t> e;
    for (const char* p = kRunIn; *p; p++) e.push_back(*p == '1');
    for (const char* p = kStart; *p; p++) e.push_back(*p == '1');
    for (int b = 0; b < 14; b++) {
        int v = b < 4 ? (a >> (3 - b)) & 1 : (flags >> (b - 4)) & 1;
        for (int i = 0; i < 3; i++) e.push_back(v ? 1 : 0);
        for (int i = 0; i < 3; i++) e.push_back(v ? 0 : 1);
    }
    return e;
}

std::vector<uint8_t> atvCcBits(uint8_t c1, uint8_t c2) {
    std::vector<uint8_t> b = {0, 0, 1};
    for (uint8_t c : {oddP(c1), oddP(c2)}) for (int i = 0; i < 8; i++) b.push_back((c >> i) & 1);
    return b;
}

AtvClock atvClock(double unixSec) {
    const time_t t = (time_t)std::floor(unixSec);
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &t);
#else
    gmtime_r(&t, &g);
#endif
    return {g.tm_year + 1900, g.tm_mon + 1, g.tm_mday, g.tm_hour, g.tm_min, g.tm_sec};
}

AtvVbiSignal atvVpsSignal(int cni, const AtvClock& c) {
    uint8_t b[13] = {};                              // words 3 .. 15
    const int pil = c.day << 15 | c.month << 11 | c.hour << 6 | c.minute;
    b[2] = 0x80;                                     // stereo sound
    b[8] = (uint8_t)((cni & 0xC0) | (pil >> 14 & 0x3F));
    b[9] = (uint8_t)(pil >> 6);
    b[10] = (uint8_t)((pil & 0x3F) << 2 | (cni >> 10 & 3));
    b[11] = (uint8_t)((cni >> 2 & 0xC0) | (cni & 0x3F));
    b[12] = 0xFF;                                    // programme type: none
    AtvVbiSignal s; s.startUs = 12.5; s.bitUs = 0.2; s.amp = 5.0 / 7;
    for (const char* p = kVpsStart; *p; p++) s.bits.push_back(*p == '1');
    for (uint8_t v : b) for (int i = 7; i >= 0; i--) { const int x = v >> i & 1; s.bits.push_back((uint8_t)x); s.bits.push_back((uint8_t)!x); }
    return s;
}

AtvVbiSignal atvVitcSignal(bool l525, int hh, int mm, int ss, int ff, bool second) {
    AtvVbiSignal s;
    s.bits.assign(90, 0);
    for (int g = 0; g < 9; g++) s.bits[(size_t)g * 10] = 1;
    auto put = [&](int at, int v, int n) { for (int i = 0; i < n; i++) s.bits[(size_t)(at + i)] = (uint8_t)(v >> i & 1); };
    put(2, ff % 10, 4); put(12, ff / 10, 2); put(22, ss % 10, 4); put(32, ss / 10, 3);
    put(42, mm % 10, 4); put(52, mm / 10, 3); put(62, hh % 10, 4); put(72, hh / 10, 2);
    s.bits[l525 ? 35 : 75] = second;                 // the field mark
    for (int i = 0; i < 82; i++) s.bits[(size_t)(82 + (i + 6) % 8)] ^= s.bits[(size_t)i];   // x^8 + 1: the bits of every residue modulo 8 add up to nothing (82 is 2 modulo 8)
    s.bitUs = l525 ? 1.0 / (113.75 * 4.5 / 286) : 64.0 / 116; s.startUs = l525 ? 10.9 : 11.2; s.amp = 0.786;
    return s;
}

AtvVbiSignal atvCgmsSignal(bool wide, bool letterbox, int copy) {
    AtvVbiSignal s; s.startUs = 11.2; s.bitUs = 2.235; s.amp = 0.7;
    uint8_t d[20] = {};
    d[0] = wide; d[1] = letterbox;
    d[6] = copy >> 1 & 1; d[7] = copy & 1;           // word 2, bits 1 and 2
    const int c = cgmsCrc(d);
    for (int i = 0; i < 6; i++) d[14 + i] = (uint8_t)(c >> (5 - i) & 1);
    s.bits = {1, 0};
    s.bits.insert(s.bits.end(), d, d + 20);
    return s;
}

AtvTtxPager::AtvTtxPager(const std::string& text, const std::string& station) : station_(station) {
    if (text.empty()) return;
    std::vector<std::string> lines(1);
    std::string word;
    for (size_t i = 0; i <= text.size(); i++) {
        const char c = i < text.size() ? text[i] : ' ';
        if (c != ' ' && c != '\n') { word += (uint8_t)c >= 0x20 && (uint8_t)c < 0x7F ? c : '?'; if (word.size() < 39) continue; }
        if (!lines.back().empty() && lines.back().size() + 1 + word.size() > 39) lines.emplace_back();
        if (!word.empty()) { if (!lines.back().empty()) lines.back() += ' '; lines.back() += word; word.clear(); }
        if (c == '\n') lines.emplace_back();
    }
    for (size_t p = 0; p * 22 < lines.size() && p < 90; p++) {
        const int page = (int)(p / 10 << 4 | p % 10);
        rows_.push_back({page, 0, ""});
        for (size_t r = 0; r < 22 && p * 22 + r < lines.size(); r++) if (!lines[p * 22 + r].empty()) rows_.push_back({page, (int)r + 2, " " + lines[p * 22 + r]});
    }
}

std::vector<uint8_t> AtvTtxPager::next(double local) {
    if (rows_.empty()) {
        const int k = (int)(seq_++ % 24);
        return k == 0 ? atvTtxPacketBits(1, 0, 0x00, "ONAIR TEST PAGE") : atvTtxPacketBits(1, k, 0, "ONAIR TELETEXT TEST ROW " + std::to_string(k));
    }
    const Row& r = rows_[(size_t)(seq_++ % rows_.size())];
    if (r.row) return atvTtxPacketBits(1, r.row, 0, r.text);
    const AtvClock c = atvClock(local);
    char h[64]; snprintf(h, sizeof h, "%-14.14s P1%02x %02d.%02d.%02d:%02d:%02d", station_.empty() ? "OnAir" : station_.c_str(), r.page, c.day, c.month, c.hour, c.minute, c.second);
    return atvTtxPacketBits(1, 0, r.page, h);
}

std::vector<uint8_t> atvTtxServiceBits(const std::string& status, double utc, int half) {
    const long day = (long)std::floor(utc / 86400), mjd = 40587 + day;
    const int sec = (int)(utc - 86400.0 * (double)day);
    auto bcd = [](int v) { return (uint8_t)(((v / 10 % 10 + 1) & 15) << 4 | ((v % 10 + 1) & 15)); };   // every digit is sent one higher
    std::vector<uint8_t> by = {ham84(0), ham84(15), ham84(0), ham84(0), ham84(0), ham84(15), ham84(15), ham84(15), ham84(3), 0, 0,   // 8/30, format 1, first page 100, no code
                               (uint8_t)(0x81 | (std::abs(half) & 31) << 1 | (half < 0 ? 0x40 : 0)),
                               (uint8_t)(0xF0 | ((mjd / 10000 % 10 + 1) & 15)), bcd((int)(mjd / 100 % 100)), bcd((int)(mjd % 100)), bcd(sec / 3600), bcd(sec / 60 % 60), bcd(sec % 60), 0xFF, 0xFF, 0xFF, 0xFF};
    for (size_t i = 0; i < 20; i++) by.push_back(oddP(i < status.size() ? (uint8_t)status[i] : (uint8_t)' '));
    std::vector<uint8_t> b;
    for (int i = 0; i < 16; i++) b.push_back(i % 2 ? 0 : 1);
    for (char c : std::string("11100100")) b.push_back(c == '1');
    for (uint8_t v : by) for (int i = 0; i < 8; i++) b.push_back((v >> i) & 1);
    return b;
}

std::vector<uint8_t> atvCaptionStream(const std::string& text) {
    std::vector<uint8_t> o;
    std::string row;
    auto flush = [&] {
        if (row.empty()) return;
        const size_t from = o.size();
        for (int c : {0x1425, 0x1425, 0x142D, 0x142D, 0x1470, 0x1470}) { o.push_back((uint8_t)(c >> 8)); o.push_back((uint8_t)c); }   // two rows rolling up, new row, row 15: each command twice
        if (row.size() & 1) row += ' ';
        o.insert(o.end(), row.begin(), row.end());
        o.resize(std::max(o.size(), from + 150), 0);      // a row stays at least 2.5 s
        row.clear();
    };
    std::string word;
    for (size_t i = 0; i <= text.size(); i++) {
        const char c = i < text.size() ? text[i] : ' ';
        if (c != ' ' && c != '\n') { word += (uint8_t)c >= 0x20 && (uint8_t)c < 0x7F ? c : '?'; if (word.size() < 32) continue; }
        if (!row.empty() && row.size() + 1 + word.size() > 32) flush();
        if (!word.empty()) { if (!row.empty()) row += ' '; row += word; word.clear(); }
        if (c == '\n') flush();
    }
    flush();
    return o;
}

std::vector<uint8_t> atvXdsStream(const std::string& network, const std::string& programme) {
    std::vector<uint8_t> o;
    auto packet = [&](uint8_t cls, uint8_t type, std::string s) {
        for (char& c : s) if ((uint8_t)c < 0x20 || (uint8_t)c > 0x7E) c = '?';
        if (s.size() > 32) s.resize(32);
        if (s.size() & 1) s += '\0';
        std::vector<uint8_t> p = {cls, type};
        p.insert(p.end(), s.begin(), s.end());
        p.push_back(0x0F);
        int sum = 0; for (uint8_t b : p) sum += b;
        p.push_back((uint8_t)((128 - sum % 128) % 128));
        o.insert(o.end(), p.begin(), p.end());
    };
    if (!network.empty()) packet(5, 1, network);
    if (!programme.empty()) packet(1, 3, programme);
    return o;
}

AtvVbi::AtvVbi() : ttx_(std::make_shared<TeletextDecoder>()) {}
void AtvVbi::reset() {
    st_ = AtvVbiStatus(); ttx_ = std::make_shared<TeletextDecoder>(); wssMiss_ = 0;
    ageStation_ = ageVps_ = ageTc_ = ageFlags_ = ageXds_ = 0; xds_.clear(); xdsNet_.clear(); xdsCall_.clear(); xdsProg_.clear(); xdsClass_ = 0; ccLast_[0] = ccLast_[1] = 0;
}
void AtvVbi::seen(std::string& s, uint32_t& age, std::string text) { s = std::move(text); age = 0; }
void AtvVbi::expire(std::string& s, uint32_t& age) { if (!s.empty() && ++age > kWssExpireLines) { s.clear(); age = 0; } }

bool AtvVbi::tryTeletext(const Level& v) {
    const char* const pat = "101010101010101011100100";
    double best = -1e9, t0 = 0;
    // the penultimate 1 of the run-in is nominally 12 us after the sync; the reference may lie 1 us earlier or 0.4 later (clause 6.3)
    for (double t = 12.0 - 12.5 * kTtxBitUs - 1.2; t <= 12.0 - 12.5 * kTtxBitUs + 0.6; t += 0.02) {
        double s = 0;
        for (int i = 0; i < 24; i++) s += (pat[i] == '1' ? 1.0 : -1.0) * v(t + (i + 0.5) * kTtxBitUs);
        if (s > best) { best = s; t0 = t; }
    }
    double hi = 0, lo = 0; int nh = 0, nl = 0;
    for (int i = 0; i < 24; i++) { const float x = v(t0 + (i + 0.5) * kTtxBitUs); if (pat[i] == '1') { hi += x; nh++; } else { lo += x; nl++; } }
    hi /= nh; lo /= nl;
    if (hi - lo < 0.2) { DIAG_DEBUG_EVERY(409939, 10, "A teletext line was skipped because its clock run-in was too weak (contrast %.2f of at least 0.20).", hi - lo); return false; }
    const double thr = 0.5 * (hi + lo);
    for (int i = 16; i < 24; i++) if ((v(t0 + (i + 0.5) * kTtxBitUs) > thr) != (pat[i] == '1')) return false;
    uint8_t unit[44] = {};
    unit[0] = 0x00; unit[1] = 0xE4;
    double bitT = t0 + 24 * kTtxBitUs;
    for (int by = 0; by < 42; by++) {
        uint8_t val = 0;
        for (int i = 0; i < 8; i++) { const bool b = v(bitT + (i + 0.5) * kTtxBitUs) > thr; if (b) val |= (uint8_t)(0x80 >> i); }
        unit[2 + by] = val;
        bitT += 8 * kTtxBitUs;
    }
    if (ttxHamming84(ttxReverse8(unit[2])) < 0 && ttxHamming84(unit[2]) < 0) { DIAG_DEBUG_EVERY(424293, 10, "A teletext line was dropped because its magazine and row address failed the Hamming 8/4 check."); return false; }
    uint8_t pes[9 + 1 + 2 + 44] = {0, 0, 1, 0xBD, 0, 0, 0x80, 0, 0};
    pes[4] = 0; pes[5] = (uint8_t)(sizeof pes - 6);
    pes[9] = 0x10; pes[10] = 0x02; pes[11] = 44;
    std::memcpy(pes + 12, unit, 44);
    ttx_->feedPes(pes, sizeof pes);
    uint8_t raw[42];
    for (int i = 0; i < 42; i++) raw[i] = ttxReverse8(unit[2 + i]);
    if (unham84(raw[0]) == 0 && unham84(raw[1]) == 15 && (unham84(raw[2]) & ~1) == 0) {   // packet 8/30 format 1: the station's status line and the clock
        std::string s;
        for (int i = 22; i < 42; i++) { const char c = (char)(raw[i] & 0x7F); s += c >= 0x20 && c < 0x7F ? c : ' '; }
        while (!s.empty() && s.back() == ' ') s.pop_back();
        int d[6]; bool ok = true;
        for (int i = 0; i < 6; i++) { d[i] = (raw[15 + i / 2] >> (i & 1 ? 0 : 4) & 15) - 1; ok = ok && d[i] >= 0 && d[i] <= 9; }
        const int h = d[0] * 10 + d[1], m = d[2] * 10 + d[3], sec = d[4] * 10 + d[5];
        if (ok && h < 24 && m < 60 && sec < 61) { char b[24]; snprintf(b, sizeof b, "%s%02d:%02d:%02d UTC", s.empty() ? "" : ", ", h, m, sec); s += b; }
        if (!s.empty()) seen(st_.station, ageStation_, s);
    }
    st_.ttxPackets++;
    return true;
}

bool AtvVbi::tryWss(const Level& v) {
    const double Ts = 0.2;
    std::string pre = std::string(kRunIn) + kStart;
    double best = -1e9, t0 = 0;
    for (double t = 10.5; t <= 11.6; t += 0.02) {
        double s = 0;
        for (size_t i = 0; i < pre.size(); i++) s += (pre[i] == '1' ? 1.0 : -1.0) * v(t + (i + 0.5) * Ts);
        if (s > best) { best = s; t0 = t; }
    }
    double hi = 0, lo = 0; int nh = 0, nl = 0;
    for (size_t i = 0; i < pre.size(); i++) { const float x = v(t0 + (i + 0.5) * Ts); if (pre[i] == '1') { hi += x; nh++; } else { lo += x; nl++; } }
    hi /= nh; lo /= nl;
    if (hi - lo < 0.25) return false;
    const double thr = 0.5 * (hi + lo);
    int wrong = 0;
    for (size_t i = 0; i < pre.size(); i++) if ((v(t0 + (i + 0.5) * Ts) > thr) != (pre[i] == '1')) wrong++;
    if (wrong > 2) return false;
    int bits = 0;
    for (int b = 0; b < 14; b++) {
        double s = 0; const double tb = t0 + (pre.size() + b * 6) * Ts;
        for (int i = 0; i < 3; i++) s += v(tb + (i + 0.5) * Ts) - v(tb + (i + 3.5) * Ts);
        bits = (bits << 1) | (s > 0 ? 1 : 0);
    }
    const int a = (bits >> 10) & 15;
    int p = 0; for (int i = 0; i < 4; i++) p += (a >> i) & 1;
    if (!(p & 1)) return false;                     // odd parity over b0..b3
    st_.wssValid = true; st_.wssAspect = a; st_.wssBits = bits; st_.wssText = atvWssAspectName(a);
    std::string f;
    static const struct { int bit; const char* name; } kFlags[] = {{4, "film"}, {5, "PALplus colour"}, {6, "PALplus helper"}, {8, "teletext subtitles"}, {11, "surround sound"}, {12, "copyright"}, {13, "copying restricted"}};
    for (const auto& k : kFlags) if (bits >> (13 - k.bit) & 1) f += (f.empty() ? "" : ", ") + std::string(k.name);
    const int os = bits >> 3 & 3;                  // bits 9 and 10
    if (os) f += (f.empty() ? "" : ", ") + std::string(os == 2 ? "subtitles in the picture" : "subtitles outside the picture");
    st_.flags = f; ageFlags_ = 0;
    return true;
}

// the level of a line's data at the middle of each bit: false when nothing is there
static double lineMax(const AtvVbi::Level& v) { double m = 0; for (double u = 12; u < 60; u += 1.7) m = std::max(m, (double)v(u)); return m; }

bool AtvVbi::tryVps(const Level& v) {
    if (lineMax(v) < 0.25) return false;
    double best = -1e9, t0 = 0;
    for (double t = 11.5; t <= 13.5; t += 0.02) {
        double s = 0;
        for (int i = 0; i < 32; i++) s += (kVpsStart[i] == '1' ? 1.0 : -1.0) * v(t + (i + 0.5) * 0.2);
        if (s > best) { best = s; t0 = t; }
    }
    if (best < 16 * 0.2) return false;
    double mid = 0;
    for (int i = 0; i < 32; i++) mid += v(t0 + (i + 0.5) * 0.2) / 32;    // the run-in has ones and zeros almost alike
    int wrong = 0;
    for (int i = 16; i < 32; i++) if ((v(t0 + (i + 0.5) * 0.2) > mid) != (kVpsStart[i] == '1')) wrong++;
    if (wrong > 1) return false;
    uint8_t b[13] = {};
    for (int i = 0; i < 104; i++) {
        const bool a = v(t0 + (32 + 2 * i + 0.5) * 0.2) > mid, c = v(t0 + (33 + 2 * i + 0.5) * 0.2) > mid;
        if (i >= 64 && a == c) return false;         // biphase: the halves of a bit differ (words 11 to 15 carry what is read here)
        if (a) b[i / 8] |= (uint8_t)(0x80 >> (i & 7));
    }
    const int cni = (b[10] & 3) << 10 | (b[11] & 0xC0) << 2 | (b[8] & 0xC0) | (b[11] & 0x3F);
    const int pil = (b[8] & 0x3F) << 14 | b[9] << 6 | b[10] >> 2;
    const int day = pil >> 15, mon = pil >> 11 & 15, h = pil >> 6 & 31, m = pil & 63;
    char s[80];
    if (day >= 1 && mon >= 1 && mon <= 12 && h < 24 && m < 60) snprintf(s, sizeof s, "station %03X, programme of %02d.%02d. %02d:%02d", cni, day, mon, h, m);
    else snprintf(s, sizeof s, "station %03X%s", cni, h == 31 ? ", no programme label" : h == 30 ? ", interrupted" : h == 29 ? ", continues" : h == 28 ? ", recording inhibited" : "");
    seen(st_.vps, ageVps_, s);
    return true;
}

bool AtvVbi::tryVitc(const Level& v, bool l525) {
    if (lineMax(v) < 0.3) return false;
    const double T = l525 ? 1.0 / (113.75 * 4.5 / 286) : 64.0 / 116;
    double best = -1e9, t0 = 0;
    for (double t = 9.3; t <= 12.8; t += 0.05) {
        double s = 0;
        for (int g = 0; g < 9; g++) s += v(t + (10 * g + 0.5) * T) - v(t + (10 * g + 1.5) * T);
        if (s > best) { best = s; t0 = t; }
    }
    if (best < 9 * 0.25) return false;
    double hi = 0, lo = 0;
    for (int g = 0; g < 9; g++) { hi += v(t0 + (10 * g + 0.5) * T) / 9; lo += v(t0 + (10 * g + 1.5) * T) / 9; }
    uint8_t b[90], par[8] = {};
    for (int i = 0; i < 90; i++) { b[i] = v(t0 + (i + 0.5) * T) > 0.5 * (hi + lo); par[i & 7] ^= b[i]; }
    for (int g = 0; g < 9; g++) if (!b[10 * g] || b[10 * g + 1]) return false;
    for (uint8_t p : par) if (p) return false;
    auto get = [&](int at, int n) { int x = 0; for (int i = 0; i < n; i++) x |= b[at + i] << i; return x; };
    const int f = get(12, 2) * 10 + get(2, 4), s = get(32, 3) * 10 + get(22, 4), m = get(52, 3) * 10 + get(42, 4), h = get(72, 2) * 10 + get(62, 4);
    if (h > 23 || m > 59 || s > 59 || f > 29) return false;
    char o[32]; snprintf(o, sizeof o, "%02d:%02d:%02d%c%02d", h, m, s, b[14] && l525 ? ';' : ':', f);
    seen(st_.timecode, ageTc_, o);
    return true;
}

bool AtvVbi::tryCgms(const Level& v) {
    const double T = 2.235;
    if (lineMax(v) < 0.3 && v(12.3) < 0.3) return false;
    double best = -1e9, t0 = 0;
    for (double t = 10.2; t <= 12.2; t += 0.05) { const double s = v(t + 0.15 * T) + v(t + 0.85 * T) - v(t - 0.3) - v(t + 1.15 * T) - v(t + 1.85 * T); if (s > best) { best = s; t0 = t; } }
    if (best < 0.8) return false;
    const double thr = 0.5 * v(t0 + 0.5 * T);
    uint8_t d[20];
    for (int i = 0; i < 20; i++) d[i] = v(t0 + (i + 2.5) * T) > thr;
    int c = 0;
    for (int i = 0; i < 6; i++) c = c << 1 | d[14 + i];
    if (c != cgmsCrc(d)) return false;
    static const char* const kCopy[4] = {"copying free", "no more copies", "one copy allowed", "copying not allowed"};
    seen(st_.flags, ageFlags_, std::string(d[0] ? "16:9, " : d[1] ? "4:3 with bars, " : "4:3, ") + kCopy[d[6] << 1 | d[7]]);
    return true;
}

// Extended data (EIA-608): packets of a class and a type, the text, 0x0F and a sum
void AtvVbi::xdsPair(uint8_t a, uint8_t b) {
    if (a >= 0x01 && a <= 0x0E) {
        if (a & 1) { xdsClass_ = a << 8 | b; xds_.assign({(char)a, (char)b}); }   // a start; the even codes go on with a packet that was interrupted
        return;
    }
    if (!xdsClass_) return;
    if (a == 0x0F) {
        int sum = 0x0F + b;
        for (char c : xds_) sum += (uint8_t)c;
        if (sum % 128 == 0) {
            std::string t;
            for (size_t i = 2; i < xds_.size(); i++) if (xds_[i] >= 0x20) t += xds_[i];
            if (xdsClass_ == 0x0501) xdsNet_ = t; else if (xdsClass_ == 0x0502) xdsCall_ = t; else if (xdsClass_ == 0x0103) xdsProg_ = t; else t.clear();
            if (!t.empty()) {
                std::string o = xdsNet_;
                if (!xdsCall_.empty()) o += (o.empty() ? "" : " ") + ("(" + xdsCall_ + ")");
                if (!xdsProg_.empty()) o += (o.empty() ? "" : ": ") + xdsProg_;
                seen(st_.xds, ageXds_, o);
            }
        }
        xdsClass_ = 0;
        return;
    }
    if (a >= 0x20 && xds_.size() < 40) { xds_ += (char)a; xds_ += (char)b; }
}

bool AtvVbi::line625(const Level& v, int line) {
    expire(st_.station, ageStation_); expire(st_.vps, ageVps_); expire(st_.timecode, ageTc_); expire(st_.flags, ageFlags_);
    const bool ttx = tryTeletext(v);
    if (!ttx && line != 23 && (((!line || line == 16) && tryVps(v)) || tryVitc(v, false))) return true;
    const bool wss = !ttx && tryWss(v);
    if (wss) wssMiss_ = 0;
    else if (wssMiss_ <= kWssExpireLines) wssMiss_++;
    else if (st_.wssValid) { st_.wssValid = false; st_.wssAspect = -1; st_.wssBits = -1; st_.wssText.clear(); }   // the transmitter stopped sending it: the picture format is unknown again
    return ttx || wss;
}

bool AtvVbi::line525(const Level& v, int line) {
    expire(st_.timecode, ageTc_); expire(st_.flags, ageFlags_); expire(st_.xds, ageXds_);
    const int row = line > 263 ? line - 263 : line;    // the same place in both fields
    if ((!row || (row >= 19 && row <= 21)) && tryCgms(v)) return true;
    if (row && row != 21) return row <= 20 && tryVitc(v, true);
    const double T = 1.0 / 0.5034965;
    double best = -1e9, t0 = 0;
    for (double t = 21.5; t <= 25.4; t += 0.05) {   // the first start bit: 23.4 us after the sync
        const double s = -v(t + 0.5 * T) - v(t + 1.5 * T) + v(t + 2.5 * T);
        if (s > best) { best = s; t0 = t; }
    }
    if (best < 0.2) return false;
    const double thr = 0.25;
    uint8_t c[2];
    for (int by = 0; by < 2; by++) {
        uint8_t val = 0; int n = 0;
        for (int i = 0; i < 8; i++) { const bool b = v(t0 + (3 + by * 8 + i + 0.5) * T) > thr; if (b) { val |= (uint8_t)(1 << i); n++; } }
        if (!(n & 1)) return false;
        c[by] = val & 0x7F;
    }
    if (line > 263) { xdsPair(c[0], c[1]); return true; }
    if (c[0] >= 0x10 && c[0] < 0x20) {                 // a command (sent twice): only the new row matters here
        const bool again = c[0] == ccLast_[0] && c[1] == ccLast_[1];
        if (!again && c[0] == 0x14 && (c[1] == 0x2D || c[1] == 0x2C) && !st_.captions.empty() && st_.captions.back() != '\n') st_.captions += '\n';
        ccLast_[0] = again ? 0 : c[0]; ccLast_[1] = c[1];
        return true;
    }
    ccLast_[0] = 0;
    for (uint8_t ch : c) if (ch >= 0x20 && ch < 0x7F) st_.captions += (char)ch;
    if (st_.captions.size() > 200) st_.captions.erase(0, st_.captions.size() - 200);
    return true;
}

} // namespace dect2
