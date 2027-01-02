// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The frame, scrambler, rates and interleaver of STANAG 4285 (Annexes A and E), shared by its receiver and that of STANAG 4529, which sends
// the same symbols at half the speed.
#pragma once
#include "dect2/hfutil/hfu_serial.h"
#include <cstdint>
#include <deque>
#include <vector>

namespace dect2::hfu {

inline std::vector<int> sync4285() {
    uint32_t r = 0b11010;    // x4 .. x0
    std::vector<int> s(80);
    for (int i = 0; i < 80; i++) { s[(size_t)i] = (int)(r & 1); const uint32_t fb = (r ^ (r >> 2)) & 1; r = (r >> 1) | (fb << 4); }
    return s;
}
inline std::vector<int> scr4285() {
    uint32_t r = 0x1FF;
    std::vector<int> s(176);
    for (int i = 0; i < 176; i++) {
        s[(size_t)i] = (int)(r & 7);
        for (int j = 0; j < 3; j++) { const uint32_t fb = (r ^ (r >> 4)) & 1; r = (r >> 1) | (fb << 8); }
    }
    return s;
}
// frame position: 1 when data, 0 when reference (of the 176 scrambled symbols): blocks 32 data + 16 reference, three times, then 32 data
inline bool isData4285(int k) { return k < 144 ? (k % 48) < 32 : true; }
inline constexpr int k3bit4285[8] = {1, 0, 2, 3, 6, 7, 5, 4};     // tribit (oldest bit first) to symbol

struct Prof4285 { int bps; bool coded; int j; int rep; int phyBits; const char* name; };
// the deinterleaver delay increment is per 4800 / 2400 / 1200 bit/s coded rate; short values: 4 / 2 / 1, long: 48 / 24 / 12
inline constexpr Prof4285 kP4285[] = {{2400, true, 4, 1, 3, "2400 bit/s coded (8-PSK), short"}, {1200, true, 2, 1, 2, "1200 bit/s coded (QPSK), short"}, {600, true, 1, 1, 1, "600 bit/s coded, short"},
                           {300, true, 1, 2, 1, "300 bit/s coded, short"}, {150, true, 1, 4, 1, "150 bit/s coded, short"}, {75, true, 1, 8, 1, "75 bit/s coded, short"},
                           {3600, false, 0, 1, 3, "3600 bit/s uncoded"}, {2400, false, 0, 1, 2, "2400 bit/s uncoded"}, {1200, false, 0, 1, 1, "1200 bit/s uncoded"},
                           {2400, true, 48, 1, 3, "2400 bit/s coded (8-PSK), long"}, {1200, true, 24, 1, 2, "1200 bit/s coded (QPSK), long"}, {600, true, 12, 1, 1, "600 bit/s coded, long"},
                           {300, true, 12, 2, 1, "300 bit/s coded, long"}, {150, true, 12, 4, 1, "150 bit/s coded, long"}, {75, true, 12, 8, 1, "75 bit/s coded, long"}};
inline constexpr int kNP4285 = (int)(sizeof kP4285 / sizeof *kP4285);

inline constexpr uint32_t kSOM = 0x03873C3C, kEOM = 0x4B65A5B2;

// convolutional (de)interleaver of Annex E: 32 rows, the row order on input is 9 n mod 32
struct Delay4285 {
    int j = 0;
    std::vector<std::deque<float>> rows;
    void init(int jj) { j = jj; rows.assign(32, {}); for (int r = 0; r < 32; r++) rows[(size_t)r].assign((size_t)(j * (31 - r)), 0.f); }
    // one cycle of 32 soft bits in row order, out: 32 soft bits in row order after the deinterleaver delay
    void cycle(const float* in, float* out) {
        for (int r = 0; r < 32; r++) {
            auto& q = rows[(size_t)r];
            q.push_back(in[r]);
            out[r] = q.front();
            q.pop_front();
        }
    }
};

// The transmitted symbols (0 .. 7, scrambled) of a test signal; hfu_serial.cpp
std::vector<int> serialSymbols(const SerialGenCfg& c, const std::vector<uint8_t>& dataBits);

}  // namespace dect2::hfu
