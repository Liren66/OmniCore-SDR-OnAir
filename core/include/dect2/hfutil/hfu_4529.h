// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// STANAG 4529, the narrow (1240 Hz) form of STANAG 4285: the same frame of 80 sync symbols and 4 x 32 data symbols with 3 x 16 known symbols
// between them, the same scrambler, code and interleaver, at 1200 symbols a second instead of 2400. So a frame lasts 213.3 ms, the
// interleavers 1.7 and 20.5 s, and the rates are 75 to 1200 bit/s coded and 600, 1200 and 1800 bit/s uncoded. The sub-carrier can be chosen
// between 800 and 2400 Hz. The rate is not announced in the signal: every one is tried. Receive only; nothing is decrypted.
// Input: complex baseband at 24 kHz with the sub-carrier at +carrierHz (upper sideband of the dial).
#pragma once
#include "dect2/hfutil/hfu_serial.h"

namespace dect2::hfu {

// What the bits of a serial modem carry: STANAG 5066 frames, start-stop text (ITA2 with 1 or 2 stop bits, 8-bit ASCII), plain 8-bit ASCII, or
// something else, which is only counted.
class BitLayers {
public:
    enum class Kind { Unknown, S5066, Ita2, AsciiAsync, AsciiSync, Opaque };
    BitLayers();
    void reset();
    void push(uint8_t bit);
    Kind kind() const { return kind_; }
    const char* kindName() const;
    uint64_t bits() const { return n_; }
    std::function<void(const std::string&)> onText;
    std::function<void(const D5066&)> on5066;
private:
    struct Uart { int data, stop; int st = -1; uint32_t v = 0; uint64_t hist = 0; int chars = 0; bool figs = false; std::string held; };
    struct Sync { bool lsb; int phase; uint64_t hist = 0; int chars = 0; std::string held; };
    void uart(Uart& u, uint8_t b, Kind k);
    void say(std::string& held, Kind k);
    Parser5066 p_;
    std::vector<Uart> u_;
    std::vector<Sync> s_;
    uint32_t reg_ = 0;
    uint64_t n_ = 0, lastFit_ = 0;
    Kind kind_ = Kind::Unknown;
};

struct S4529Status {
    int state = 0;               // 0 searching, 1 the frame is found, 2 the rate is known and bits come out
    double cfoHz = 0;            // from the sub-carrier
    double snrDb = 0;            // in 3 kHz
    double spreadMs = 0;         // between the first and the last path
    std::string mode;            // e.g. "300 bit/s coded, long interleaver"
    std::string why;             // what the name rests on, in plain words
    double codeFit = 0;          // share of the received code bits that agree with the decoded ones, weighted
    uint64_t frames = 0, bitsOut = 0;
    std::string content;         // see BitLayers::kindName
};

class Stanag4529Rx {
public:
    explicit Stanag4529Rx(double carrierHz = 1800);
    ~Stanag4529Rx();
    void setCarrier(double hz);          // 800 .. 2400
    // -1 every rate; 0 1200 coded, 1 600, 2 300, 3 150, 4 75 (short, or + 10 for long), 6 1800 uncoded, 7 1200 uncoded, 8 600 uncoded
    void forceProfile(int p);
    void reset();
    void push(const cf32* x, size_t n);
    void setBitSink(std::function<void(uint8_t)> cb);
    void setEventSink(std::function<void(const std::string&)> cb);
    void setTextSink(std::function<void(const std::string&)> cb);
    void setD5066Sink(std::function<void(const D5066&)> cb);
    S4529Status status() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

struct S4529GenCfg {
    int bps = 300;               // 75 .. 1200 coded; 600, 1200, 1800 uncoded
    bool longIntl = false, coded = true;
    double carrierHz = 1800, leadSec = 0.05, tailSec = 0.05;
};
std::vector<cf32> genStanag4529(const S4529GenCfg& c, const std::vector<uint8_t>& dataBits);
std::vector<uint8_t> ita2Bits(const std::string& text, int stopBits);   // start-stop bits of capital letters, figures and spaces, for tests

}  // namespace dect2::hfu
