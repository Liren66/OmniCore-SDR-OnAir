// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The "EB200 protocol" of Rohde & Schwarz monitoring receivers (PR100, EB200, EB500, EM100, DDF255): SCPI command text and the binary data
// stream. Pure functions, no sockets. Never tried on a real device.
// From the manuals (PR100 operating manual, remote control and data streams; EB200 manual): magic 0x000EB200, the 16-byte header with a
// sequence number, attribute tag and length, tag 901 = IF, the trace part (item count, optional header length, selector flags), the names of
// the IF optional header's fields, one 16-bit IQ pair being 4 bytes, the TRAC:UDP:TAG:ON / FLAG:ON command forms.
// Assumed (not readable in the pages seen): the field offsets and widths below follow the manual's field order; reserved byte and
// optional-header length are one byte each; I and Q are interleaved; the SWAP flag's value; IF mode 1 = 16 bit, 2 = 32 bit; the SCPI short
// forms for attenuator and gain; MGC being a threshold in dBuV (higher = less gain).
#pragma once
#include "dect2/common/ring.h"   // cf32
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

namespace dect2 {
namespace eb200 {

constexpr uint32_t kMagic = 0x000EB200;
constexpr uint16_t kTagIf = 901;
constexpr uint32_t kFlagSwap = 0x20000000u;   // assumed; with an optional header the byte order is read from its mode field instead
constexpr size_t kHeader = 16, kAttr = 4, kTrace = 8;

inline uint32_t rd(const uint8_t* p, int bytes, bool little) {
    uint32_t v = 0;
    for (int i = 0; i < bytes; i++) v = (v << 8) | p[little ? bytes - 1 - i : i];
    return v;
}

struct IfPacket {
    uint16_t seq = 0;
    size_t pairs = 0;                  // IQ pairs
    int bits = 16;                     // 16 or 32
    bool little = false;               // byte order of the optional header and the samples
    const uint8_t* data = nullptr;     // pairs * bits / 4 bytes, inside the packet
    // from the optional header, 0 where it is not there
    double sampleRate = 0, bandwidthHz = 0, centerHz = 0;
};

enum class Parse { Ok, Other, Bad };   // Other: a sound packet of another stream; Bad: not to be used

// One packet of n bytes (a datagram, or one framed out of TCP). Every length comes from the network.
inline Parse parseIf(const uint8_t* p, size_t n, IfPacket& out) {
    if (n < kHeader + kAttr || rd(p, 4, false) != kMagic) return Parse::Bad;
    const uint16_t tag = (uint16_t)rd(p + kHeader, 2, false);
    const size_t alen = rd(p + kHeader + 2, 2, false);
    if (alen > n - kHeader - kAttr) return Parse::Bad;   // cut short
    if (tag != kTagIf) return Parse::Other;
    if (alen < kTrace) return Parse::Bad;
    const uint8_t* t = p + kHeader + kAttr;
    const uint32_t items = rd(t, 2, false);
    const size_t opt = t[3];
    if (items == 0 || items > 0x7fff || opt > alen - kTrace) return Parse::Bad;
    const size_t bytes = alen - kTrace - opt;
    if (bytes != items * 4u && bytes != items * 8u) return Parse::Bad;
    out = IfPacket{};
    out.seq = (uint16_t)rd(p + 8, 2, false);
    out.pairs = items;
    out.bits = bytes == items * 4u ? 16 : 32;
    const uint8_t* o = t + kTrace;
    out.data = o + opt;
    out.little = (rd(t + 4, 4, false) & kFlagSwap) != 0;
    if (opt >= 2) {
        const uint32_t mode = rd(o, 2, false);   // 1 or 2, so its two bytes give the order away
        if (mode == 1 || mode == 2) out.little = false;
        else if (mode == 0x100 || mode == 0x200) out.little = true;
    }
    if (opt >= 8) out.sampleRate = rd(o + 4, 4, out.little);
    if (opt >= 12) out.centerHz = rd(o + 8, 4, out.little);
    if (opt >= 16) out.bandwidthHz = rd(o + 12, 4, out.little);
    if (opt >= 44) out.centerHz += 4294967296.0 * rd(o + 40, 4, out.little);   // upper 32 bits (above 4.29 GHz)
    return Parse::Ok;
}

// pk.pairs samples, full scale 1.0
inline void samples(const IfPacket& pk, cf32* out) {
    const uint8_t* d = pk.data;
    if (pk.bits == 16) {
        for (size_t i = 0; i < pk.pairs; i++, d += 4)
            out[i] = cf32((int16_t)rd(d, 2, pk.little) / 32768.f, (int16_t)rd(d + 2, 2, pk.little) / 32768.f);
    } else {
        for (size_t i = 0; i < pk.pairs; i++, d += 8)
            out[i] = cf32((float)((int32_t)rd(d, 4, pk.little) / 2147483648.0), (float)((int32_t)rd(d + 4, 4, pk.little) / 2147483648.0));
    }
}

// The length of the packet that starts a byte stream (TCP): 0 = more bytes needed, -1 = no packet starts here
inline long framedSize(const uint8_t* p, size_t n) {
    static const uint8_t magic[4] = {0x00, 0x0E, 0xB2, 0x00};
    for (size_t i = 0; i < 4 && i < n; i++) if (p[i] != magic[i]) return -1;
    if (n < kHeader + kAttr) return 0;
    const size_t len = kHeader + kAttr + rd(p + kHeader + 2, 2, false);
    return n < len ? 0 : (long)len;
}

// ------------------------------------------------------------------ SCPI commands, each line ends with "\n"

inline std::string num(const char* head, double v) { char b[64]; snprintf(b, sizeof b, "%s %.0f\n", head, v); return b; }
inline std::string cmdFreq(double hz) { return num("FREQ", hz); }
inline std::string cmdBandwidth(double hz) { return num("BAND", hz); }
inline std::string cmdIfMode(int bits) { return std::string("SYST:IF:REM:MODE ") + (bits == 32 ? "LONG" : bits == 16 ? "SHORT" : "OFF") + "\n"; }
// mode: "auto", "on" or "off"
inline std::string cmdAttenuator(const std::string& mode) {
    if (mode == "auto") return "INP:ATT:AUTO ON\n";
    return std::string("INP:ATT:AUTO OFF\nINP:ATT:STAT ") + (mode == "on" ? "ON" : "OFF") + "\n";
}
// OnAir's gain 0..140 dB (more = louder) onto the MGC threshold 110..-30 dBuV
inline std::string cmdGain(bool agc, double gainDb) {
    if (agc) return "GCON:MODE AGC\n";
    const double g = gainDb < 0 ? 0 : gainDb > 140 ? 140 : gainDb;
    return "GCON:MODE MGC\n" + num("GCON", std::floor(110.0 - g + 0.5));
}
inline std::string traceLine(bool udp, const char* verb, const std::string& ip, int port, const char* tail) {
    return std::string("TRAC:") + (udp ? "UDP" : "TCP") + ":" + verb + " \"" + ip + "\"," + std::to_string(port) + tail + "\n";
}
// the device sends the IF stream to ip:port (our own address)
inline std::string cmdTraceOn(bool udp, const std::string& ip, int port) {
    return traceLine(udp, "TAG:ON", ip, port, ",IF") + traceLine(udp, "FLAG:ON", ip, port, ",\"SWAP\",\"OPT\"");
}
inline std::string cmdTraceDelete(bool udp, const std::string& ip, int port) { return traceLine(udp, "DEL", ip, port, ""); }

} // namespace eb200
} // namespace dect2
