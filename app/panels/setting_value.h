// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a typed driver setting becomes when its field is left (setting_row_ui.h draws the field). No ImGui here, so test_tx_control covers it.
#pragma once
#include "dect2/common/str.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>

namespace settingui {

using dect2::RadioSetting;

// whole numbers in full (2000000, not 2e+06): some drivers read a setting only up to the 'e'
inline std::string numberText(double v) {
    if (v == 0) return "0";
    if (std::fabs(v) < 1e15 && v == std::floor(v)) return dect2::str::number("%.0f", v);
    return dect2::str::number("%.10g", v);
}

// the same number, however it is written. An unset value ("") is no number: it never equals a typed one, not even 0
inline bool sameNumber(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty()) return false;
    return numberText(atof(a.c_str())) == numberText(atof(b.c_str()));
}

// A typed number: clamped only to the driver's own reported scale. True when it differs from `stored` ("" = unset), with the new value in v.
inline bool takeNumber(const RadioSetting& r, const std::string& stored, double x, std::string& v) {
    if (r.maxV > r.minV) x = std::min(r.maxV, std::max(r.minV, x));
    if (r.step >= 1) x = std::round(x);
    const std::string nv = numberText(x);
    if (sameNumber(nv, stored)) return false;
    v = nv;
    return true;
}

// The field of an unset gain stage: a number (its unit may follow) sets the stage; empty or anything else leaves it following the level.
inline bool takeStageText(const RadioSetting& r, const std::string& text, std::string& v) {
    char* end = nullptr;
    const double x = strtod(text.c_str(), &end);
    if (end == text.c_str() || !std::isfinite(x)) return false;
    std::string rest = end;
    std::erase(rest, ' ');
    if (!rest.empty() && rest != r.unit) return false;
    return takeNumber(r, "", x, v);
}

// receive: a value equal to the driver's default is not kept
inline bool clearIfDefault(const RadioSetting& r, std::string& v, bool changed) {
    if (changed && (v == r.def || (r.type == RadioSetting::Number && sameNumber(v, r.def)))) v.clear();
    return changed;
}

inline bool isTxStage(const RadioSetting& r) { return r.key.starts_with("txgain."); }

} // namespace settingui
