// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola Basic Privacy with the user's own key (see motorola_bp.h, also for the sources).
#include "dect2/voicekeys/motorola_bp.h"
#include "dect2/common/str.h"
#include <cctype>
#include <cstdio>

namespace dect2 {
namespace voicekeys {

namespace {
uint16_t valueOfNumber(int n) {
    static const uint16_t kBase[8] = {0x1F00, 0xE300, 0x2503, 0x4A05, 0x2618, 0x4B28, 0x2B49, 0x4D89};   // the numbers 1, 2, 4 ... 128
    static const uint16_t k208[16] = {0x84D0, 0x85DF, 0x8AD3, 0x8BDC, 0xB6D5, 0xB7DA, 0xB8D6, 0xB9D9,
                                      0xD0DA, 0xD1D5, 0xDED9, 0xDFD6, 0xE2DF, 0xE3D0, 0xECDC, 0xEDD3};   // the numbers 208..223
    if (n >= 208 && n <= 223) return k208[n - 208];
    uint16_t v = 0;
    for (int b = 0; b < 8; b++) if (n >> b & 1) v ^= kBase[b];
    return v;
}
} // namespace

bool motorolaBpValue(const std::vector<uint8_t>& key, uint16_t& value) {
    if (key.size() == 1 && key[0]) value = valueOfNumber(key[0]);
    else if (key.size() == 2 && (key[0] || key[1])) value = (uint16_t)(key[0] << 8 | key[1]);
    else return false;
    return true;
}

std::string motorolaBpParse(const std::string& text, std::vector<uint8_t>& key) {
    key.clear();
    static const char* const kRule = "Motorola-BP needs the key number, 1 to 255, or its 16 bit value as 4 hex digits";
    std::string t = str::trimSpace(text);
    if (t.empty()) return std::string("the key is empty: ") + kRule;
    const bool hex = t.size() == 6 && t[0] == '0' && (t[1] == 'x' || t[1] == 'X');
    if (hex) t.erase(0, 2);
    bool dec = true, allHex = true;
    for (char c : t) { dec = dec && std::isdigit((unsigned char)c); allHex = allHex && std::isxdigit((unsigned char)c); }
    if (t.size() == 4 && allHex) {
        const unsigned v = (unsigned)std::stoul(t, nullptr, 16);
        if (!v) return "the value 0000 is not a key";
        key = {(uint8_t)(v >> 8), (uint8_t)v};
        return std::string();
    }
    if (!dec || t.size() > 3) return kRule;
    const int n = std::stoi(t);
    if (n < 1 || n > 255) return "the key number is 1 to 255, got " + std::to_string(n);
    key = {(uint8_t)n};
    return std::string();
}

std::string motorolaBpText(const std::vector<uint8_t>& key) {
    if (key.size() == 1) return std::to_string(key[0]);
    if (key.size() != 2) return std::string();
    char b[8];
    std::snprintf(b, sizeof b, "%02X%02X", key[0], key[1]);
    return b;
}

void motorolaBpApply(uint16_t value, uint8_t bits49[49]) {
    for (int i = 0; i < 48; i++) if (i < 8 || i > 11) bits49[i] ^= (uint8_t)(value >> (15 - i % 16) & 1);
}

} // namespace voicekeys
} // namespace dect2
