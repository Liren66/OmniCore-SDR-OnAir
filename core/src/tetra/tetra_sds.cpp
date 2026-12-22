// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tetra/tetra_sds.h"
#include "dect2/tetra/tetra_sdstext.h"
#include "dect2/common/diag.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace dect2::tetra {

namespace {
uint64_t take(const Bits& b, size_t& p, int n) { uint64_t v = 0; for (int i = 0; i < n; i++) v = v << 1 | (b[p++] & 1); return v; }
void put(Bits& b, uint64_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((uint8_t)((v >> i) & 1)); }
// #973: a payload that is plain ASCII (some systems send text under their own protocol identifier or coding scheme): the text, after up to
// `maxSkip` header octets. Every octet must be printable (or CR / LF / TAB; NUL padding at the end is dropped) and at least 3 must be left, so
// binary data stays hex. skipped: the header octets passed over.
bool asciiPayload(const Bits& b, size_t at, size_t n, int maxSkip, std::string& out, int& skipped) {
    const size_t nb = n / 8;
    std::vector<uint8_t> d(nb);
    for (size_t i = 0; i < nb; i++) { uint8_t v = 0; for (int k = 0; k < 8; k++) v = (uint8_t)(v << 1 | (b[at + 8 * i + k] & 1)); d[i] = v; }
    size_t end = nb;
    while (end > 0 && d[end - 1] == 0) end--;
    for (int s = 0; s <= maxSkip && (size_t)s + 3 <= end; s++) {
        bool ok = true;
        for (size_t i = (size_t)s; i < end && ok; i++) ok = (d[i] >= 0x20 && d[i] < 0x7F) || d[i] == '\r' || d[i] == '\n' || d[i] == '\t';
        if (!ok) continue;
        out.assign(d.begin() + s, d.begin() + (long)end);
        for (char& c : out) if (c == '\r' || c == '\t') c = ' ';
        skipped = s;
        return true;
    }
    return false;
}

// a payload whose layout is not decoded: the PID, the bit count and the n bits from `at` as hex bytes (the last byte padded with zero bits)
std::string pidHex(const Bits& b, size_t at, size_t n, int pid) {
    char head[48]; snprintf(head, sizeof head, "PID 0x%02X, %zu bits: ", (unsigned)pid, n);
    std::string s = head;
    size_t q = at;
    for (size_t i = 0; i < n; i += 8) {
        const size_t k = std::min<size_t>(8, n - i);
        const unsigned v = (unsigned)take(b, q, (int)k) << (8 - k);
        char h[8]; snprintf(h, sizeof h, i ? " %02X" : "%02X", v);
        s += h;
    }
    return s;
}
// SDS-TRANSFER (EN 300 392-2 table 29.14) from its message type: passes q over the header to the user data. False when it is another message
// type or cut short. The forward address is any of table 29.18: short number, SSI, TSI or an external subscriber number (a digit count, 4 bits
// a digit, a dummy digit after an odd count).
bool tlTransfer(const Bits& b, size_t& q, size_t end, int& msgRef) {
    if (q + 16 > end) return false;
    if (take(b, q, 4) != 0) return false;            // message type 0: SDS-TRANSFER
    take(b, q, 3);                                    // delivery report request, service selection / short form report
    const bool stored = take(b, q, 1);
    msgRef = (int)take(b, q, 8);
    if (!stored) return true;
    if (q + 8 > end) return false;
    take(b, q, 5);                                    // validity period
    const int fat = (int)take(b, q, 3);
    size_t al;
    if (fat == 0) al = 8;
    else if (fat == 1) al = 24;
    else if (fat == 2) al = 48;
    else if (fat == 7) al = 0;
    else if (fat == 3) {
        if (q + 8 > end) return false;
        const size_t n = (size_t)take(b, q, 8);
        al = 4 * (n + (n & 1));
    } else return false;
    if (q + al > end) return false;
    q += al;
    return true;
}
// "timestamp used" and the text coding scheme (tables 29.28, 29.45, 29.48), then the timestamp when it is used: q ends on what follows
bool tsTcs(const Bits& b, size_t& q, size_t end, int& tcs) {
    if (q + 8 > end) return false;
    const bool ts = take(b, q, 1);
    tcs = (int)take(b, q, 7);
    if (ts) { if (q + 24 > end) return false; q += 24; }
    return true;
}
// the text from q to end in coding scheme tcs; a scheme not decoded here: plain ASCII as text, else "coding N, hex ..."
std::string textOf(const Bits& b, size_t q, size_t end, int tcs) {
    std::string t;
    int skip = 0;
    if (decodeSdsText(b, q, end - q, tcs, t) || asciiPayload(b, q, end - q, 0, t, skip)) return t;
    t = "coding " + std::to_string(tcs) + ", hex";
    for (size_t i = q; i + 8 <= end; i += 8) { size_t k = i; char h[4]; snprintf(h, sizeof h, " %02X", (unsigned)take(b, k, 8)); t += h; }
    return t;
}
std::string partText(int seq, int count) { char s[48]; snprintf(s, sizeof s, "part %d of %d", seq, count); return s; }
// the user data header (tables 29.45 to 29.47) from its length octet, then the text: a concatenated text message header (clause 29.5.10, an
// 8-bit or 16-bit reference, the number of parts and this part's number) makes the message a part
bool udhText(const Bits& b, size_t q, size_t end, int tcs, SdsMsg& o) {
    if (q + 8 > end) return false;
    const size_t udhl = 8 * (size_t)take(b, q, 8);    // octets of header elements after this length octet
    const size_t hend = q + udhl;
    if (hend > end) return false;
    while (q + 16 <= hend) {
        const int id = (int)take(b, q, 8);
        const size_t len = 8 * (size_t)take(b, q, 8);
        if (q + len > hend) return false;
        if ((id == 0 && len == 24) || (id == 8 && len == 32)) {
            size_t k = q;
            const int ref = (int)take(b, k, id == 0 ? 8 : 16), count = (int)take(b, k, 8), seq = (int)take(b, k, 8);
            if (count > 0 && seq >= 1 && seq <= count) {   // a count of 0: the element is ignored (clause 29.5.11.8)
                o.partKind = 1; o.partRef = id == 8 ? 0x10000 | ref : ref; o.partCount = count; o.partSeq = seq;
            }
        }
        q += len;
    }
    q = hend;
    o.kind = "text";
    o.text = textOf(b, q, end, tcs);
    if (o.partKind) o.source = partText(o.partSeq, o.partCount);
    return true;
}
// the whole user data of a concatenated SDS (clause 29.5.14.12): under a text PID the text SDU without any SDS-TL header (0x02 / 0x09: the
// reserved bit and the coding scheme; 0x82 / 0x89 / 0x8A: the timestamp flag, coding scheme and timestamp); any other PID is read as a
// D-SDS-DATA with that PID would be
bool decodeInner(const Bits& ud, int innerPid, int issi, SdsMsg& o) {
    if (innerPid < 0 || innerPid == 0x0C || innerPid == 0x8C) return false;
    const bool text = innerPid == 0x02 || innerPid == 0x09 || innerPid == 0x82 || innerPid == 0x89 || innerPid == 0x8A;
    if (text) {
        size_t q = 0;
        int tcs = 0;
        if (innerPid < 0x80) { if (ud.size() < 8) return false; q = 1; tcs = (int)take(ud, q, 7); }
        else if (!tsTcs(ud, q, ud.size(), tcs)) return false;
        o = SdsMsg();
        o.valid = true; o.callingIssi = issi; o.dataType = 3; o.pid = innerPid;
        if (innerPid == 0x8A) return udhText(ud, q, ud.size(), tcs, o);
        o.kind = "text"; o.text = textOf(ud, q, ud.size(), tcs);
        return true;
    }
    if (ud.size() + 8 > 2047) return false;           // longer than one D-SDS-DATA can say: shown as hex by the caller
    if (!parseSdsData(buildSdsData(issi < 0 ? 0 : issi, ud, innerPid), o)) return false;
    o.callingIssi = issi;
    return true;
}
int64_t signedOf(uint64_t v, int n) { return (v & (1ull << (n - 1))) ? (int64_t)v - (int64_t)(1ull << n) : (int64_t)v; }
const int kErrM[8] = {2, 20, 200, 2000, 20000, 200000, 1000000, -1};   // position error upper bounds (code 7 unknown)
double speedOf(int k) { return k <= 28 ? (double)k : k == 127 ? -1.0 : 16.0 * std::pow(1.038, k - 13); }

// bounds-checked bit reader for the long report: any read past `end` marks it failed and returns 0
struct Rd {
    const Bits& b; size_t p, end; bool bad = false;
    uint64_t get(int n) { if (bad || p + (size_t)n > end) { bad = true; return 0; } return take(b, p, n); }
    size_t left() const { return bad || p > end ? 0 : end - p; }
};
const double kConf[8] = {50, 68, 80, 90, 95, 99, 99.9, -1};
}

const char* lipReasonText(int r) {
    static const char* t[33] = {"powered on", "powered off", "emergency", "push-to-talk", "status", "transmit inhibit on", "transmit inhibit off", "system access (TMO)",
        "DMO on", "enter service", "service loss", "cell reselection", "low battery", "connected to car kit", "disconnected from car kit", "transfer initialisation",
        "arrival at destination", "arrival at a defined location", "approaching a defined location", "SDS type 1 entered", "user application", "lost location",
        "regained location", "leaving point", "ambience listening", "start of temporary reporting", "return to normal reporting", "call setup type 1", "call setup type 2",
        "positioning device on", "positioning device off", "", "response to immediate request"};
    if (r >= 0 && r <= 32) return t[r];
    if (r == 129) return "maximum reporting interval";
    if (r == 130) return "maximum reporting distance";
    return "";
}

double lipHorizUncM(int k) { return k >= 63 || k < 0 ? -1.0 : 5.0 * std::pow(1.2, k) - 4.0; }

double lipAltitudeM(int v) {
    if (v <= 0 || v > 2047) return -1e9;
    if (v <= 1201) return -200.0 + (v - 1);
    if (v <= 1926) return 1000.0 + 2.0 * (v - 1201);
    return 2450.0 + 75.0 * (v - 1926);
}

bool parseLipShort(const Bits& b, size_t p, SdsMsg& o) {
    if (b.size() < p + 76) return false;
    if (take(b, p, 2) != 0) return false;                 // PDU type 0: short location report
    o.timeElapsed = (int)take(b, p, 2);
    const int64_t lo = signedOf(take(b, p, 25), 25), la = signedOf(take(b, p, 24), 24);
    o.lon = (double)lo * 360.0 / (double)(1 << 25);
    o.lat = (double)la * 180.0 / (double)(1 << 24);
    o.posErrorM = kErrM[take(b, p, 3)];
    o.speedKmh = speedOf((int)take(b, p, 7));
    const int d = (int)take(b, p, 4);
    o.headingDeg = d == 15 ? -1 : (int)std::lround(d * 22.5);
    const int addType = (int)take(b, p, 1);
    const int data = (int)take(b, p, 8);
    if (addType == 0) o.reason = data;
    o.hasPos = std::fabs(o.lat) <= 90 && std::fabs(o.lon) <= 180;
    o.lipPdu = 0;
    o.horizUncM = o.posErrorM;
    if (o.hasPos) {
        o.source = "LIP short location report";
        if (addType == 0 && lipReasonText(o.reason)[0]) { o.source += ", reason: "; o.source += lipReasonText(o.reason); }
    }
    return o.hasPos;
}


bool parseLipLong(const Bits& b, size_t p, size_t end, SdsMsg& o) {
    if (end > b.size()) end = b.size();
    Rd r{b, p, end};
    if (r.get(2) != 1 || r.get(4) != 3) return false;     // PDU type 1 (long location message), extension 3 (long location report)
    SdsMsg m = o;
    m.lipPdu = 1;
    const int timeType = (int)r.get(2);
    if (timeType == 1) m.timeElapsed = (int)r.get(2);
    else if (timeType == 2) {
        m.tpDay = (int)r.get(5); m.tpHour = (int)r.get(5); m.tpMin = (int)r.get(6); m.tpSec = (int)r.get(6);
        m.hasTimePos = !r.bad && m.tpDay >= 1 && m.tpHour <= 23 && m.tpMin <= 59 && m.tpSec <= 59;
    } else if (timeType == 3) { DIAG_DEBUG_EVERY(767779, 5, "A LIP long location report has the reserved time type 3, so OnAir SDR ignores it."); return false; }
    const int shape = (int)r.get(4);
    m.shape = shape;
    auto point = [&] {
        const int64_t lo = signedOf(r.get(25), 25), la = signedOf(r.get(24), 24);
        m.lon = (double)lo * 360.0 / (double)(1 << 25);
        m.lat = (double)la * 180.0 / (double)(1 << 24);
    };
    auto altitude = [&] {
        m.altRef = (int)r.get(1);
        const double a = lipAltitudeM((int)r.get(11));
        if (a > -1e8) { m.hasAlt = true; m.altM = a; }
    };
    static const char* shapeName[11] = {"no location", "point", "circle", "ellipse", "point with altitude", "circle with altitude", "ellipse with altitude",
                                        "circle with altitude and uncertainty", "ellipse with altitude and uncertainty", "arc", "point and position error"};
    bool pos = true;
    switch (shape) {
    case 0: pos = false; break;
    case 1: point(); break;
    case 2: point(); m.horizUncM = lipHorizUncM((int)r.get(6)); break;
    case 3: case 6: case 8:
        point(); m.horizUncM = lipHorizUncM((int)r.get(6)); r.get(6); r.get(8);
        if (shape >= 6) altitude();
        if (shape == 8) r.get(3);
        m.confidencePct = (int)kConf[r.get(3)];
        break;
    case 4: point(); altitude(); break;
    case 5: point(); m.horizUncM = lipHorizUncM((int)r.get(6)); altitude(); break;
    case 7: point(); m.horizUncM = lipHorizUncM((int)r.get(6)); altitude(); r.get(3); break;
    case 9: point(); r.get(16); m.horizUncM = 2.0 * (double)r.get(16); r.get(8); r.get(8); m.confidencePct = (int)kConf[r.get(3)]; break;
    case 10: point(); m.horizUncM = kErrM[r.get(3)]; m.posErrorM = (int)m.horizUncM; break;
    default: DIAG_DEBUG_EVERY(609222, 5, "A LIP long location report has the reserved location shape %d, so OnAir SDR ignores it.", shape); return false;
    }
    const int vt = (int)r.get(3);
    static const int vbits[8] = {0, 7, 10, 15, 21, 15, 21, 32};
    if (r.left() < (size_t)vbits[vt]) r.bad = true;
    if (!r.bad && vt) {
        const int hv = (int)r.get(7);
        m.speedKmh = speedOf(hv);
        if (vt == 2 || vt == 4 || vt == 6 || vt == 7) r.get(3);
        if (vt == 3 || vt == 4 || vt == 7) {
            const int sign = (int)r.get(1), vv = (int)r.get(7);
            const double v = speedOf(vv);
            if (v >= 0) { m.hasVert = true; m.vertKmh = sign ? -v : v; }
            if (vt == 4 || vt == 7) r.get(3);
        }
        if (vt >= 5) { m.headingDeg = (int)std::lround((double)r.get(8) * 360.0 / 256.0) % 360; if (vt >= 6) r.get(3); }
    }
    m.ackRequested = (int)r.get(1);
    const int addType = (int)r.get(1);
    const int add = (int)r.get(8);
    if (r.bad) { DIAG_DEBUG_EVERY(367383, 5, "A LIP long location report ends before its fixed part is complete, so OnAir SDR drops it."); return false; }
    if (addType == 0) m.reason = add;
    // type 5 elements: identifier 5 bits, length 6 bits (0: a 7 bit extension counts octets from 8), data; fill bits shorter than an element end it
    while (r.left() >= 11) {
        const int id = (int)r.get(5);
        size_t len = (size_t)r.get(6);
        if (len == 0) len = ((size_t)r.get(7) + 7) * 8;
        if (r.bad || len > r.left()) break;
        const size_t next = r.p + len;
        Rd e{b, r.p, next};
        if (id == 17 && len >= 28 && e.get(4) == 1) m.terminalIssi = (int)e.get(24);
        else if (id == 6 && len >= 8) m.msgRef = (int)e.get(8);
        else if (id == 12 && len >= 8) m.resultCode = (int)e.get(8);
        else if (id == 15 && len >= 16) m.statusValue = (int)e.get(16);
        r.p = next;
    }
    m.hasPos = pos && !r.bad && std::fabs(m.lat) <= 90 && std::fabs(m.lon) <= 180;
    m.source = std::string("LIP long location report, ") + shapeName[shape];
    if (addType == 0 && lipReasonText(m.reason)[0]) { m.source += ", reason: "; m.source += lipReasonText(m.reason); }
    if (m.statusValue >= 0) { char t[40]; snprintf(t, sizeof t, ", status %d", m.statusValue); m.source += t; }
    o = m;
    return true;
}

bool parseLip(const Bits& b, size_t p, size_t end, SdsMsg& o) {
    if (end > b.size()) end = b.size();
    if (p + 2 > end) return false;
    const int type = (int)(((b[p] & 1) << 1) | (b[p + 1] & 1));
    if (type == 0) { if (p + 76 > end) return false; return parseLipShort(b, p, o); }
    if (type == 1) return parseLipLong(b, p, end, o);
    return false;
}

bool parseStatus(const Bits& b, SdsMsg& o) {
    o = SdsMsg();
    size_t p = 0;
    if (b.size() < 5 + 2 + 16) return false;
    if (take(b, p, 5) != 8) return false;                 // D-STATUS
    const int cpti = (int)take(b, p, 2);
    if (cpti == 1 || cpti == 2) { if (b.size() < p + 24) return false; o.callingIssi = (int)take(b, p, 24); }
    if (cpti == 2) { if (b.size() < p + 24) return false; take(b, p, 24); }
    if (b.size() < p + 16) return false;
    const int st = (int)take(b, p, 16);
    char t[32]; snprintf(t, sizeof t, "status %d (0x%04X)", st, st);
    o.kind = "status"; o.text = t; o.valid = true;
    return true;
}

bool parseSdsData(const Bits& b, SdsMsg& o) {
    o = SdsMsg();
    size_t p = 0;
    if (b.size() < 5 + 2 + 2) return false;
    if (take(b, p, 5) != 15) return false;                // D-SDS-DATA
    const int cpti = (int)take(b, p, 2);
    if (cpti == 1 || cpti == 2) { if (b.size() < p + 24) return false; o.callingIssi = (int)take(b, p, 24); }
    if (cpti == 2) { if (b.size() < p + 24) return false; take(b, p, 24); }   // extension (country / network): not used
    if (b.size() < p + 2) return false;
    o.dataType = (int)take(b, p, 2);
    size_t len;
    if (o.dataType == 0) len = 16; else if (o.dataType == 1) len = 32; else if (o.dataType == 2) len = 64;
    else { if (b.size() < p + 11) return false; len = (size_t)take(b, p, 11); }
    if (b.size() < p + len) return false;
    o.valid = true;
    o.kind = "status / data";
    o.text = std::to_string(len) + " bits";
    if (o.dataType == 3 && len >= 8) {
        o.pid = (int)take(b, p, 8);
        const size_t rest = len - 8;
        const size_t payloadAt = p;
        bool decoded = false;
        if (o.pid == 0x0A && rest >= 2) {
            SdsMsg lip;
            if (parseLip(b, p, p + rest, lip) && (lip.hasPos || lip.lipPdu == 1)) {
                decoded = true;
                o.kind = lip.hasPos ? "location" : "status / data";
                o.lipPdu = lip.lipPdu; o.shape = lip.shape; o.hasPos = lip.hasPos; o.lat = lip.lat; o.lon = lip.lon; o.posErrorM = lip.posErrorM; o.speedKmh = lip.speedKmh;
                o.headingDeg = lip.headingDeg; o.timeElapsed = lip.timeElapsed; o.reason = lip.reason;
                o.hasAlt = lip.hasAlt; o.altM = lip.altM; o.altRef = lip.altRef; o.horizUncM = lip.horizUncM; o.confidencePct = lip.confidencePct;
                o.hasVert = lip.hasVert; o.vertKmh = lip.vertKmh; o.hasTimePos = lip.hasTimePos; o.tpDay = lip.tpDay; o.tpHour = lip.tpHour; o.tpMin = lip.tpMin; o.tpSec = lip.tpSec;
                o.terminalIssi = lip.terminalIssi; o.msgRef = lip.msgRef; o.resultCode = lip.resultCode; o.statusValue = lip.statusValue; o.ackRequested = lip.ackRequested;
                o.source = lip.source;
                if (lip.hasPos) { char t[96]; snprintf(t, sizeof t, "%.5f, %.5f", lip.lat, lip.lon); o.text = t; }
                else { o.text = lip.source; }
            }
        } else if ((o.pid == 0x02 || o.pid == 0x09) && rest >= 8) {
            const int tcs = (int)(take(b, p, 8) & 0x7F);   // reserved bit, then the text coding scheme (table 29.29)
            std::string t;
            int skip = 0;
            if (!decodeSdsText(b, p, rest - 8, tcs, t) && !asciiPayload(b, p, rest - 8, 0, t, skip)) {  // a scheme not decoded here: plain ASCII as text, else hex
                t = "coding " + std::to_string(tcs) + ", hex";
                for (size_t i = 0; i + 8 <= rest - 8; i += 8) { char h[4]; snprintf(h, sizeof h, " %02X", (unsigned)take(b, p, 8)); t += h; }
            }
            o.kind = "text"; o.text = t;
            decoded = true;
        } else if ((o.pid == 0x82 || o.pid == 0x89 || o.pid == 0x8A) && rest >= 4) {
            // text messaging over the SDS transport layer (EN 300 392-2 clause 29.4.2): SDS-TRANSFER (message type, delivery report request,
            // service selection, storage, message reference, when stored the validity and forward address), then the timestamp flag, the text
            // coding scheme, the timestamp and the text; PID 0x8A puts a user data header before the text (one part of a long text, #973)
            size_t q = p;
            const size_t end = p + rest;
            size_t k = p;
            const int mt = (int)take(b, k, 4);
            int ref = -1, tcs = 0;
            if (mt == 0) {
                if (tlTransfer(b, q, end, ref) && tsTcs(b, q, end, tcs)) {
                    o.msgRef = ref;
                    if (o.pid == 0x8A) decoded = udhText(b, q, end, tcs, o);
                    else {
                        std::string t;
                        int skip = 0;
                        if (decodeSdsText(b, q, end - q, tcs, t) || asciiPayload(b, q, end - q, 0, t, skip)) { o.kind = "text"; o.text = t; decoded = true; }
                    }
                }
            } else if ((mt == 1 || mt == 2) && rest >= 4 + 4 + 16) {   // SDS-REPORT / SDS-ACK: 4 control bits, the delivery status, the message reference
                q = k;
                take(b, q, 4);
                const int status = (int)take(b, q, 8);
                o.msgRef = (int)take(b, q, 8);
                char t[80]; snprintf(t, sizeof t, "%s: message %d, delivery status 0x%02X", mt == 1 ? "delivery report" : "acknowledgement", o.msgRef, (unsigned)status);
                o.text = t; decoded = true;
            }
        } else if ((o.pid == 0x0C || o.pid == 0x8C) && rest >= 24) {
            // a concatenated SDS (clause 29.5.14, #973): with PID 0x8C the SDS-TRANSFER header first, then the concatenation control (table
            // 29.60: PDU type 0, reference type, the reference extension when present, the short reference, the number of parts, this part's
            // number), the protocol identifier of the whole message in part 1, then this part's share of the user data
            size_t q = p;
            const size_t end = p + rest;
            int ref = -1;
            const bool tlOk = o.pid == 0x0C || tlTransfer(b, q, end, ref);
            if (o.pid == 0x8C && tlOk) o.msgRef = ref;
            if (tlOk && q + 8 + 16 <= end && take(b, q, 3) == 0) {
                const bool extRef = take(b, q, 1);
                int cref = 0;
                bool ok = true;
                if (extRef) { if (q + 8 + 4 + 16 > end) ok = false; else cref = (int)take(b, q, 8) << 4; }
                if (ok) {
                    cref |= (int)take(b, q, 4);
                    const int count = (int)take(b, q, 8), seq = (int)take(b, q, 8);
                    int inner = -1;
                    if (seq == 1) { if (q + 8 > end) ok = false; else inner = (int)take(b, q, 8); }
                    if (ok && count >= 1 && seq >= 1 && seq <= count) {
                        o.partKind = 2; o.partRef = cref; o.partCount = count; o.partSeq = seq; o.innerPid = inner;
                        o.partBits.assign(b.begin() + (long)q, b.begin() + (long)end);
                        // the part alone: part 1 decodes as far as it goes, a later part as ASCII when it is plain text
                        SdsMsg one;
                        std::string t;
                        int skip = 0;
                        if (seq == 1 && decodeInner(o.partBits, inner, o.callingIssi, one) && one.kind == "text") { o.kind = "text"; o.text = one.text; }
                        else if (asciiPayload(b, q, end - q, 0, t, skip)) { o.kind = "text"; o.text = t; }
                        else o.text = "waiting for the other parts";
                        o.source = partText(seq, count);
                        decoded = true;
                    }
                }
            }
        }
        // any other protocol identifier: plain ASCII as text (after at most 2 header octets), else the raw bits as hex, not dots. Not for the
        // identifiers that are binary by definition (EN 300 392-2 table 29.21): OTAK key management (1), end-to-end encrypted (8), location (10)
        if (!decoded && rest >= 24 && o.pid != 0x01 && o.pid != 0x08 && o.pid != 0x0A && o.pid != 0x0C && o.pid != 0x8C) {
            std::string t;
            int skip = 0;
            if (asciiPayload(b, payloadAt, rest, 2, t, skip)) {
                char s[64]; snprintf(s, sizeof s, "PID 0x%02X, ASCII text", (unsigned)o.pid);
                o.kind = "text"; o.text = t; o.source = s; decoded = true;
            }
        }
        if (!decoded && rest > 0) o.text = pidHex(b, payloadAt, rest, o.pid);
    }
    return true;
}

Bits buildLipShort(double lat, double lon, int err, int spd, int dir, int tel, int reason) {
    Bits b;
    put(b, 0, 2); put(b, (uint64_t)tel, 2);
    put(b, (uint64_t)((int64_t)std::llround(lon * (double)(1 << 25) / 360.0) & ((1 << 25) - 1)), 25);
    put(b, (uint64_t)((int64_t)std::llround(lat * (double)(1 << 24) / 180.0) & ((1 << 24) - 1)), 24);
    put(b, (uint64_t)err, 3); put(b, (uint64_t)spd, 7); put(b, (uint64_t)dir, 4);
    put(b, 0, 1); put(b, (uint64_t)reason, 8);
    return b;
}

Bits buildLipLong(const LipLongSpec& c) {
    Bits b;
    put(b, 1, 2); put(b, 3, 4);
    put(b, (uint64_t)c.timeType, 2);
    if (c.timeType == 1) put(b, (uint64_t)c.timeElapsed, 2);
    else if (c.timeType == 2) { put(b, (uint64_t)c.day, 5); put(b, (uint64_t)c.hour, 5); put(b, (uint64_t)c.minute, 6); put(b, (uint64_t)c.second, 6); }
    put(b, (uint64_t)c.shape, 4);
    auto point = [&] {
        put(b, (uint64_t)((int64_t)std::llround(c.lon * (double)(1 << 25) / 360.0) & ((1 << 25) - 1)), 25);
        put(b, (uint64_t)((int64_t)std::llround(c.lat * (double)(1 << 24) / 180.0) & ((1 << 24) - 1)), 24);
    };
    auto alt = [&] { put(b, (uint64_t)c.altRef, 1); put(b, (uint64_t)c.altValue, 11); };
    switch (c.shape) {
    case 0: break;
    case 1: point(); break;
    case 2: point(); put(b, (uint64_t)c.hpu, 6); break;
    case 3: case 6: case 8:
        point(); put(b, (uint64_t)c.hpu, 6); put(b, (uint64_t)c.minorAxis, 6); put(b, (uint64_t)c.angle, 8);
        if (c.shape >= 6) alt();
        if (c.shape == 8) put(b, (uint64_t)c.altUnc, 3);
        put(b, (uint64_t)c.confidence, 3);
        break;
    case 4: point(); alt(); break;
    case 5: point(); put(b, (uint64_t)c.hpu, 6); alt(); break;
    case 7: point(); put(b, (uint64_t)c.hpu, 6); alt(); put(b, (uint64_t)c.altUnc, 3); break;
    case 9: point(); put(b, (uint64_t)c.inner, 16); put(b, (uint64_t)c.outer, 16); put(b, (uint64_t)c.startAngle, 8); put(b, (uint64_t)c.stopAngle, 8); put(b, (uint64_t)c.confidence, 3); break;
    case 10: point(); put(b, (uint64_t)c.posErr, 3); break;
    default: break;
    }
    put(b, (uint64_t)c.velType, 3);
    const int vt = c.velType;
    if (vt) {
        put(b, (uint64_t)c.hv, 7);
        if (vt == 2 || vt == 4 || vt == 6 || vt == 7) put(b, (uint64_t)c.hvUnc, 3);
        if (vt == 3 || vt == 4 || vt == 7) { put(b, (uint64_t)c.vvSign, 1); put(b, (uint64_t)c.vv, 7); if (vt != 3) put(b, (uint64_t)c.vvUnc, 3); }
        if (vt >= 5) { put(b, (uint64_t)c.dirExt, 8); if (vt >= 6) put(b, (uint64_t)c.dirUnc, 3); }
    }
    put(b, (uint64_t)c.ack, 1); put(b, (uint64_t)c.addType, 1); put(b, (uint64_t)c.addData, 8);
    for (const LipType5& t : c.type5) {
        put(b, (uint64_t)t.id, 5);
        if (t.data.size() <= 63 && !t.data.empty()) put(b, t.data.size(), 6);
        else { put(b, 0, 6); put(b, (t.data.size() + 7) / 8 - 7, 7); }
        b.insert(b.end(), t.data.begin(), t.data.end());
        if (t.data.size() > 63) for (size_t i = t.data.size(); i % 8; i++) b.push_back(1);   // fill bits are ones
    }
    return b;
}

Bits buildSdsData(int issi, const Bits& ud, int pid) {
    Bits b;
    put(b, 15, 5); put(b, 1, 2); put(b, (uint64_t)issi, 24); put(b, 3, 2);
    put(b, 8 + ud.size(), 11); put(b, (uint64_t)pid, 8);
    b.insert(b.end(), ud.begin(), ud.end());
    return b;
}

Bits buildSdsText(int issi, const std::string& s) {
    Bits ud;
    put(ud, 1, 8);   // coding scheme: ISO 8859-1
    for (char c : s) put(ud, (uint8_t)c, 8);
    return buildSdsData(issi, ud, 0x02);
}

namespace {
void putTransfer(Bits& b, int msgRef) { put(b, 0, 4); put(b, 0, 2); put(b, 0, 1); put(b, 0, 1); put(b, (uint64_t)msgRef & 0xFF, 8); }   // not stored
}

Bits buildSdsTlText(int issi, int msgRef, int tcs, const std::vector<uint8_t>& text) {
    Bits ud;
    putTransfer(ud, msgRef);
    put(ud, 0, 1); put(ud, (uint64_t)tcs & 0x7F, 7);
    for (uint8_t c : text) put(ud, c, 8);
    return buildSdsData(issi, ud, 0x82);
}

std::vector<Bits> buildSdsUdhText(int issi, int msgRef, int ref, int tcs, const std::vector<std::vector<uint8_t>>& segments) {
    std::vector<Bits> out;
    for (size_t i = 0; i < segments.size(); i++) {
        Bits ud;
        putTransfer(ud, msgRef + (int)i);
        put(ud, 0, 1); put(ud, (uint64_t)tcs & 0x7F, 7);
        put(ud, 5, 8);                                                  // header length: one element of 2 + 3 octets
        put(ud, 0, 8); put(ud, 3, 8);                                   // concatenated text message, 8-bit reference
        put(ud, (uint64_t)ref & 0xFF, 8); put(ud, segments.size(), 8); put(ud, i + 1, 8);
        for (uint8_t c : segments[i]) put(ud, c, 8);
        out.push_back(buildSdsData(issi, ud, 0x8A));
    }
    return out;
}

std::vector<Bits> buildSdsConcat(int issi, bool tl, int msgRef, int ref, int innerPid, const Bits& userData, size_t partOctets) {
    std::vector<Bits> out;
    const size_t per = std::max<size_t>(1, partOctets) * 8;
    const size_t n = std::max<size_t>(1, (userData.size() + per - 1) / per);
    for (size_t i = 0; i < n; i++) {
        Bits ud;
        if (tl) putTransfer(ud, msgRef + (int)i);
        const bool ext = ref > 15;
        put(ud, 0, 3); put(ud, ext, 1);
        if (ext) put(ud, (uint64_t)(ref >> 4) & 0xFF, 8);
        put(ud, (uint64_t)ref & 15, 4); put(ud, n, 8); put(ud, i + 1, 8);
        if (i == 0) put(ud, (uint64_t)innerPid, 8);
        const size_t a = i * per, e = std::min(userData.size(), a + per);
        ud.insert(ud.end(), userData.begin() + (long)a, userData.begin() + (long)e);
        out.push_back(buildSdsData(issi, ud, tl ? 0x8C : 0x0C));
    }
    return out;
}

std::vector<uint8_t> packSds7bit(const std::string& ascii) {
    const size_t nbits = ascii.size() * 7;
    std::vector<uint8_t> o((nbits + 7) / 8, 0);
    for (size_t k = 0; k < ascii.size(); k++)
        for (int j = 0; j < 7; j++) { const size_t bit = 7 * k + (size_t)j; o[bit / 8] |= (uint8_t)((((uint8_t)ascii[k] >> j) & 1) << (bit % 8)); }
    return o;
}

bool SdsJoin::add(const SdsMsg& m, int to, double now, SdsMsg& whole) {
    if (m.partKind == 0 || m.partCount < 1 || m.partSeq < 1 || m.partSeq > m.partCount) return false;
    open_.erase(std::remove_if(open_.begin(), open_.end(), [&](const Open& e) { return now - e.t0 > kLifeSec || now < e.t0; }), open_.end());
    auto it = std::find_if(open_.begin(), open_.end(), [&](const Open& e) {
        return e.kind == m.partKind && e.issi == m.callingIssi && e.to == to && e.ref == m.partRef && e.count == m.partCount;
    });
    if (it == open_.end()) {
        if (open_.size() >= 32) open_.erase(open_.begin());   // the oldest unfinished message gives way
        Open e;
        e.kind = m.partKind; e.issi = m.callingIssi; e.to = to; e.ref = m.partRef; e.count = m.partCount; e.t0 = now;
        e.have.assign((size_t)m.partCount, 0); e.texts.resize((size_t)m.partCount); e.bits.resize((size_t)m.partCount);
        open_.push_back(std::move(e));
        it = open_.end() - 1;
    }
    Open& e = *it;
    const size_t k = (size_t)m.partSeq - 1;
    if (e.have[k]) return false;
    e.have[k] = 1; e.texts[k] = m.text; e.bits[k] = m.partBits;
    if (m.partSeq == 1) e.innerPid = m.innerPid;
    if (std::find(e.have.begin(), e.have.end(), 0) != e.have.end()) return false;
    if (e.kind == 1) {
        whole = SdsMsg();
        whole.valid = true; whole.callingIssi = e.issi; whole.dataType = 3; whole.pid = 0x8A; whole.kind = "text";
        for (const std::string& t : e.texts) whole.text += t;
    } else {
        Bits all;
        for (const Bits& p : e.bits) all.insert(all.end(), p.begin(), p.end());
        if (!decodeInner(all, e.innerPid, e.issi, whole)) {
            whole = SdsMsg();
            whole.valid = true; whole.callingIssi = e.issi; whole.dataType = 3; whole.pid = e.innerPid; whole.kind = "status / data";
            whole.text = pidHex(all, 0, all.size(), e.innerPid);
        }
    }
    char src[64]; snprintf(src, sizeof src, "joined from %d parts", e.count);
    whole.source = whole.source.empty() ? std::string(src) : whole.source + ", " + src;
    open_.erase(it);
    return true;
}

} // namespace dect2::tetra
