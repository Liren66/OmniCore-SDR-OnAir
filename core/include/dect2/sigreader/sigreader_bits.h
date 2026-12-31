// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the part that works on bits: text in the usual alphabets, HDLC frames and the length of a repeating frame, with
// nothing known about polarity, bit order or where a character starts. Every combination is read side by side.
// The score of a text is in bits: log2 of how much likelier the words are in written language than in coin tosses (the letter frequencies of
// English, of Russian for MTK-2; start, stop and parity bits and constant-ratio words count too). Coin tosses reach a score of S with a chance
// of at most 2^-S for each place a text could start, and words that follow four characters seen before count nothing, so an idle pattern or a
// repeated frame earns no score.
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::sigreader {

using Bits = std::vector<uint8_t>;   // one bit (0/1) per element

enum class Alphabet { Ita2, Mtk2, Ita3, Ccir476, Ascii7, Ascii8 };
enum class Parity { None, Even, Odd };
const char* alphabetName(Alphabet a);

constexpr double kMinTextScore = 45;   // about 2^30 places to start in ten minutes at 9600 Bd, all combinations together

struct TextFound {
    Alphabet alphabet = Alphabet::Ita2;
    Parity parity = Parity::None;      // ASCII 7 only
    bool startStop = false;            // each character has a start and a stop bit
    bool twice = false;                // CCIR 476: every character sent twice, five characters apart (the FEC mode)
    bool inverted = false;
    bool lsbFirst = true;
    uint64_t firstBit = 0, endBit = 0; // place in the stream
    double score = 0;                  // bits, see above
    std::string text;                  // UTF-8
    std::string how() const;           // "ITA2, start and stop bits, inverted, first bit lowest"
};

struct HdlcFrame { uint64_t firstBit = 0; bool nrzi = false, inverted = false; int checkBits = 16; std::vector<uint8_t> data; };   // without the checksum

class BitReader {
public:
    BitReader();
    ~BitReader();
    void reset();
    void push(const uint8_t* bits, size_t n);
    std::vector<TextFound> texts() const;            // best first, no two about the same bits; the one still growing included
    const std::vector<HdlcFrame>& frames() const;    // the last 200 with a right checksum
    uint64_t bitsSeen() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

struct Repeat {
    int length = 0;                    // bits, 0: none found
    double agree = 0;                  // share of bits equal to the one a length earlier
    double sigma = 0;                  // how far that stands above chance
    int fixedBits = 0;                 // places in the frame that (nearly) always hold the same bit
};
Repeat findRepeat(const Bits& b, int minLen = 16, int maxLen = 4096);

// Words of the alphabets, for the test signal (sigreader_bits.cpp says where each table comes from)
std::vector<uint32_t> encodeWords(const std::string& utf8, Alphabet a);
int wordBits(Alphabet a);

} // namespace dect2::sigreader
