// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Data in the vertical blanking interval of an analogue picture: teletext (EN 300 706, system B), wide screen signalling (EN 300 294, line 23) and line 21 closed captions (EIA-608,
// its timing from memory of the standard, not checked against it). Works on the video of one line as a function of the time after the sync's leading edge, black 0, white 1.
#pragma once
#include "dect2/tv/teletext.h"
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct AtvVbiStatus {
    uint64_t ttxPackets = 0;
    bool wssValid = false; int wssAspect = -1;      // the 4 aspect bits b0 (msb here) .. b3
    int wssBits = -1;                               // all 14 bits, b0 the most significant; -1 none
    std::string wssText;
    std::string captions;                           // the last 200 characters of line 21 field 1
    std::string station;                            // 625 lines: teletext packet 8/30, the station's status line and its clock (UTC)
    std::string vps;                                // 625 lines: line 16, the station code and the start of the programme for video recorders
    std::string timecode;                           // vertical interval time code, HH:MM:SS:FF
    std::string flags;                              // what WSS (625) or CGMS-A (525) says besides the picture format: film, subtitles, copy protection
    std::string xds;                                // 525 lines: extended data service on line 21 of the second field, station and programme
};

class AtvVbi {
public:
    AtvVbi();
    using Level = std::function<float(double us)>;
    void reset();
    // a blanking line (true: data found); line: its number in the frame, 1 .. 625 or 525; 0 not known (everything is tried)
    bool line625(const Level& v, int line = 0);     // teletext, WSS, VPS, time code
    bool line525(const Level& v, int line = 0);     // captions, XDS, CGMS-A, time code
    const AtvVbiStatus& status() const { return st_; }
    std::shared_ptr<TeletextDecoder> teletext() const { return ttx_; }
private:
    bool tryTeletext(const Level& v);
    bool tryWss(const Level& v);
    bool tryVps(const Level& v);
    bool tryVitc(const Level& v, bool l525);
    bool tryCgms(const Level& v);
    void xdsPair(uint8_t a, uint8_t b);
    void seen(std::string& s, uint32_t& age, std::string text);   // new text, or the same again
    void expire(std::string& s, uint32_t& age);
    uint32_t ageStation_ = 0, ageVps_ = 0, ageTc_ = 0, ageFlags_ = 0, ageXds_ = 0;
    std::string xds_, xdsNet_, xdsCall_, xdsProg_;  // the packet being collected; what came so far
    int xdsClass_ = 0; uint8_t ccLast_[2] = {0, 0};
    static constexpr uint32_t kWssExpireLines = 6000;   // data lines tried without finding WSS (about 7 s of a 625-line signal): the last picture format is dropped
    uint32_t wssMiss_ = 0;
    AtvVbiStatus st_;
    std::shared_ptr<TeletextDecoder> ttx_;
};

const char* atvWssAspectName(int bits);             // the 4 bits b0 b1 b2 b3 as written in EN 300 294 table 1
// for the test transmitter: the transmitted bits of a teletext packet (clock run-in, framing code, 42 bytes LSB first); row 0: a header of page number; rows 1..23: 40 characters
std::vector<uint8_t> atvTtxPacketBits(int mag, int row, int page, const std::string& text);
// the 5 MHz elements of line 23; flags: WSS bits 4 .. 13 (bit 0 here is WSS bit 4): 0 film, 4 teletext subtitles, 8 copyright, 9 copying restricted
std::vector<uint8_t> atvWssElements(int aspectBits, int flags = 0);
std::vector<uint8_t> atvCcBits(uint8_t c1, uint8_t c2); // start bits and two bytes with odd parity
// one line's data as it goes on the air: NRZ elements of bitUs from startUs after the line's start, a one at the level amp (white 1)
struct AtvVbiSignal { std::vector<uint8_t> bits; double startUs = 0, bitUs = 1, amp = 0.5; };
struct AtvClock { int year = 2000, month = 1, day = 1, hour = 0, minute = 0, second = 0; };
AtvClock atvClock(double unixSec);
AtvVbiSignal atvVpsSignal(int cni, const AtvClock& start);                      // EN 300 231: the 12-bit station code and the programme's label (its start)
AtvVbiSignal atvVitcSignal(bool l525, int hour, int minute, int second, int frame, bool secondField);
AtvVbiSignal atvCgmsSignal(bool wide, bool letterbox, int copy);                 // IEC 61880, line 20; copy: 0 free, 1 no more, 2 once, 3 never
// a text as teletext pages of 22 rows from page 100 on, packet after packet for ever; an empty text: one test page
class AtvTtxPager {
public:
    AtvTtxPager() = default;
    AtvTtxPager(const std::string& text, const std::string& station);
    std::vector<uint8_t> next(double localSec);   // localSec: the time of day the page headers show (Unix time + the local offset)
private:
    struct Row { int page = 0, row = 0; std::string text; };
    std::vector<Row> rows_;
    std::string station_;
    uint64_t seq_ = 0;
};
std::vector<uint8_t> atvTtxServiceBits(const std::string& status, double utcSec, int offsetHalfHours);   // packet 8/30 format 1
std::vector<uint8_t> atvCaptionStream(const std::string& text);                 // line 21 field 1: roll-up captions of the text, two bytes a frame
std::vector<uint8_t> atvXdsStream(const std::string& network, const std::string& programme);   // line 21 field 2

} // namespace dect2
