// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include <array>

namespace dect2 {

// The bandwidths of the LoRa (raw) transmitter, in the order of its list (key lora.bwIdx)
struct LoraRawBandwidth {
    int setting;                  // the receiver's code (kLrBwCodes, loraRawBwHz gives the exact width)
    const char* label;
};

// Keep the first four entries in their original TX preset order: LoRa APRS uses the same key.
inline constexpr std::array<LoraRawBandwidth, 14> kLoraRawBandwidths{{
    {62, "62.5 kHz"}, {125, "125 kHz"}, {250, "250 kHz"}, {500, "500 kHz"},
    {8, "7.8 kHz"}, {10, "10.4 kHz"}, {15, "15.6 kHz"}, {20, "20.8 kHz"}, {31, "31.25 kHz"}, {41, "41.7 kHz"},
    {203, "203 kHz (2.4 GHz)"}, {406, "406 kHz (2.4 GHz)"}, {812, "812 kHz (2.4 GHz)"}, {1625, "1625 kHz (2.4 GHz)"},
}};

} // namespace dect2
