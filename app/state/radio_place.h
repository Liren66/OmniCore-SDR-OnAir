// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A radio on the network can stand somewhere else than this computer (#1056). While such a radio with a location of its own is the chosen one,
// the settings store (rx_prefs.cpp) gives and takes that location in place of the station's, so every map, distance, pass and report follows
// and the station's own location stays as it was. Several radios behind one OnAir server each have theirs.
#pragma once
#include <cstring>
#include <string>

namespace radioplace {

constexpr const char* kPrefix = "radioPlace.";

// The part of the location a settings key holds, "" for every other key
inline const char* part(const char* key) {
    if (!std::strcmp(key, "adsbLat")) return ".lat";
    if (!std::strcmp(key, "adsbLon")) return ".lon";
    if (!std::strcmp(key, "rxAltM")) return ".alt";
    if (!std::strcmp(key, "adsbLocCleared")) return ".cleared";
    return "";
}

// Where a settings key is kept while `place` is in force ("" = the station's own location)
inline std::string storeKey(const std::string& place, const char* key) {
    const char* p = place.empty() ? "" : part(key);
    return *p ? place + p : std::string(key);
}

inline bool isPlaceKey(const char* key) { return !std::strncmp(key, kPrefix, std::strlen(kPrefix)); }

// The name of a radio's location: its settings key (radioKeyOf), and for a radio behind a server the radio's name there
inline std::string placeOf(const std::string& radioKey, const std::string& behind) {
    if (radioKey.empty()) return "";
    std::string s = kPrefix + radioKey;
    if (!behind.empty()) s += "/" + behind;
    for (char& c : s) if (c == '=' || c == '|' || c == '\n' || c == '\r' || c == ' ') c = '_';
    return s;
}

}  // namespace radioplace
