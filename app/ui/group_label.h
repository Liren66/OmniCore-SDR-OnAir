// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The headings of the mode lists are kept in capitals (mode_table.cpp and its translations: other files look them up by that text) and shown in
// normal case. Latin with its accents and Cyrillic are lowered, other scripts stay. No ImGui here, so tests/app/test_mode_groups.cpp checks it.
#pragma once
#include <cstdint>
#include <set>
#include <string>

namespace grouplabel {

inline uint32_t lowerOf(uint32_t c, bool turkish) {
    if (turkish && c == 'I') return 0x131;
    if (c >= 'A' && c <= 'Z') return c + 32;
    if (c >= 0xC0 && c <= 0xDE && c != 0xD7) return c + 32;
    if (c == 0x130) return 'i';
    if ((c >= 0x100 && c <= 0x137) || (c >= 0x14A && c <= 0x177)) return c | 1;
    if ((c >= 0x139 && c <= 0x148) || (c >= 0x179 && c <= 0x17E)) return c & 1 ? c + 1 : c;
    if (c >= 0x410 && c <= 0x42F) return c + 32;
    if (c == 0x401) return 0x451;
    return c;
}
inline uint32_t next(const std::string& s, size_t& i) {
    const unsigned char b = (unsigned char)s[i++];
    const int n = b >= 0xF0 ? 3 : b >= 0xE0 ? 2 : b >= 0xC0 ? 1 : 0;
    uint32_t c = n == 3 ? b & 7 : n == 2 ? b & 15 : n == 1 ? b & 31 : b;
    for (int k = 0; k < n && i < s.size(); k++) c = (c << 6) | ((unsigned char)s[i++] & 63);
    return c;
}
inline void put(std::string& o, uint32_t c) {
    if (c < 0x80) o += (char)c;
    else if (c < 0x800) { o += (char)(0xC0 | (c >> 6)); o += (char)(0x80 | (c & 63)); }
    else if (c < 0x10000) { o += (char)(0xE0 | (c >> 12)); o += (char)(0x80 | ((c >> 6) & 63)); o += (char)(0x80 | (c & 63)); }
    else { o += (char)(0xF0 | (c >> 18)); o += (char)(0x80 | ((c >> 12) & 63)); o += (char)(0x80 | ((c >> 6) & 63)); o += (char)(0x80 | (c & 63)); }
}

// "BROADCAST RADIO" -> "Broadcast radio"; abbreviations stay. German keeps a capital on every word (its nouns have one).
inline std::string sentence(const std::string& s, const std::string& lang) {
    static const std::set<std::string> keep = {"TV", "HF", "FSK", "RFID", "KW", "KB", "KF", "\xD0\xA2\xD0\x92", "\xD0\x9A\xD0\x92"};
    std::string o, word;
    bool first = true;
    const auto flush = [&] {
        if (word.empty()) return;
        if (keep.count(word)) o += word;
        else if (word == "LORA") o += "LoRa";
        else {
            const bool cap = first || lang == "de";
            for (size_t i = 0, n = 0; i < word.size(); n++) { const uint32_t c = next(word, i); put(o, n == 0 && cap ? c : lowerOf(c, lang == "tr")); }
        }
        first = false;
        word.clear();
    };
    bool mixed = false;   // a name that is not in capitals ("Kris custom modes", a plug-in's) is left as it is
    for (size_t i = 0; i < s.size();) { const uint32_t c = next(s, i); if (c >= 'a' && c <= 'z') mixed = true; }
    if (mixed) return s;
    for (char c : s) {
        if (c == ' ' || c == '-' || c == '&' || c == '.') { flush(); o += c; }
        else word += c;
    }
    flush();
    return o;
}

}  // namespace grouplabel
