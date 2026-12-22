// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Keeps a map inside the panel it is drawn in. Many screens ask for "at least 200 units wide" and a phone's portrait panel is narrower
// than that once the display scale is applied, so the map (and the buttons laid over it) ran out of its border (#991).
#pragma once
#include <algorithm>

namespace mapfit {

// The width a map may take: what it asked for, never more than the room left in its panel (and never under a sliver).
inline float width(float wanted, float room) { return std::max(8.f, std::min(wanted, room > 8.f ? room : wanted)); }

// Where the right-hand layer panel may start: never into the left third of a map, scaled with the display.
inline bool roomForPanel(float mapW, float panelW, float margin, float minLeft) { return mapW - panelW - margin >= minLeft; }

}  // namespace mapfit
