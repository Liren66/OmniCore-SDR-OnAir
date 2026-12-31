// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where a SafetyNET message applies, read from its text, for the map.
//
// The address bytes of the packet are not decoded: their binary layout is not in a public specification. What is public is the written
// C-code address of the IMO International SafetyNET Manual, "60N010W30025" (rectangle: south-west corner 60 N 010 W, 30 degrees north,
// 025 degrees east) and "56N034W035" (circle: centre 56 N 034 W, radius 035 nautical miles); it is understood where a text quotes it.
#pragma once
#include "inmc_tel.h"
#include <string>
#include <vector>

namespace dect2 {
namespace inmc {

// The written C-code address, exactly and nothing else. False for NAVAREA (2 characters) and coastal (4) codes and for impossible values.
bool areaFromAddressCode(const std::string& code, InmcArea& out);

// Positions, circles, rectangles (quoted C-codes) and polygons named in a message text. Reads at most 16 kB, keeps at most 32 areas
// and 64 points in all.
std::vector<InmcArea> areasFromText(const std::string& text);

}  // namespace inmc
}  // namespace dect2
