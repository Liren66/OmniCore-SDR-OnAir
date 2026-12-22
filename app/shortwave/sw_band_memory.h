// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The last frequency used in each band of the Shortwave screen (no ImGui: tested in test_shortwave_mode). A frequency is only kept for, and
// only given back to, the band that holds it: a band button can never open another band. The broadcast and the amateur bands have their own
// keys because both lists have a 60 m and a 15 m.
#pragma once
#include <map>
#include <string>

namespace swbands {

struct Span { std::string key; double loKhz = 0, hiKhz = 0, tuneKhz = 0; };

inline bool holds(const Span& b, double khz) { return khz >= b.loKhz && khz <= b.hiKhz; }

class Memory {
public:
    // true when the kept frequency changed (then it goes to the settings)
    bool keep(const Span& b, double khz) {
        if (b.key.empty() || !holds(b, khz)) return false;
        double& v = last_[b.key];
        if (v > 0 && khz > v - 0.4 && khz < v + 0.4) return false;
        v = khz;
        return true;
    }
    // where the band's button goes: the last frequency used in it, else its usual one
    double open(const Span& b) const {
        const auto it = last_.find(b.key);
        return it != last_.end() && holds(b, it->second) ? it->second : b.tuneKhz;
    }
private:
    std::map<std::string, double> last_;
};

}  // namespace swbands
