// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// ADS-B (#958): is an aircraft a helicopter? The emitter category the aircraft sends decides (A7 = rotorcraft, DO-260B); any other category
// means it is not. Only when no category was received, the type from the aircraft database is used: an ICAO Doc 8643 description that starts
// with H ("H1T", "H2T"), or one of the common helicopter type designators of Doc 8643 for databases that give the designator only.
#pragma once
#include <cctype>
#include <cstring>
#include <string>

namespace rotor {

// "H1T": H, the number of engines (or C for coupled), the engine type (P piston, T turboprop/turboshaft, J jet, E electric, R rocket)
inline bool helicopterDescription(const std::string& d) {
    return d.size() == 3 && d[0] == 'H' && (std::isdigit((unsigned char)d[1]) || d[1] == 'C') && d[2] && std::strchr("PTJER", d[2]) != nullptr;
}

// Common helicopter type designators (ICAO Doc 8643)
inline bool helicopterDesignator(const std::string& t) {
    static const char* const kHeli[] = {
        "R22", "R44", "R66", "EC20", "EC30", "EC35", "EC45", "EC55", "EC75", "AS32", "AS3B", "AS50", "AS55", "AS65", "A109", "A119",
        "A139", "A169", "A189", "H160", "B06", "B06T", "B105", "BK17", "B212", "B407", "B412", "B427", "B429", "B430", "B47G", "B505",
        "S61", "S76", "S92", "H60", "H47", "H64", "UH1", "MD52", "MD60", "H500", "H269", "EXPL", "NH90", "EH10", "PUMA", "LYNX", "ALH",
        "KA32", "MI2", "MI8", "MI24", "MI26", "G2CA", "EN28", "EN48",
    };
    std::string u;
    for (char c : t) if (!std::isspace((unsigned char)c)) u += (char)std::toupper((unsigned char)c);
    for (const char* h : kHeli) if (u == h) return true;
    return false;
}

// category: "A7", "A3", ... or "" when none was received. dbType: the type from the aircraft database ("" when unknown).
inline bool isRotorcraft(const std::string& category, const std::string& dbType) {
    if (!category.empty()) return category == "A7";
    return helicopterDescription(dbType) || helicopterDesignator(dbType);
}

// True when the helicopter comes from the database type alone (the details panel says why the icon was chosen)
inline bool rotorcraftByType(const std::string& category, const std::string& dbType) { return category.empty() && isRotorcraft(category, dbType); }

}  // namespace rotor
