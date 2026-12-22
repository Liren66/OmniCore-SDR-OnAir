// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window (#983): which satellites the pass list and "take every listed pass" use, the satellites followed by hand (more than one),
// and whether a pass saves its IQ recording.
#pragma once
#include <algorithm>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

namespace passpick {

inline bool contains(const std::vector<int>& v, int norad) { return std::find(v.begin(), v.end(), norad) != v.end(); }

// A satellite's passes are listed (and taken by "take every listed pass") when "only the ticked satellites" is off, when it is ticked in the
// satellite list, or when nothing is ticked at all (an empty choice would hide every pass).
inline bool listedSat(bool onlyTicked, const std::vector<int>& ticked, int norad) {
    return !onlyTicked || ticked.empty() || contains(ticked, norad);
}

// Adds the satellite to the followed ones, or takes it away when it is there already. True when it is followed afterwards.
inline bool toggle(std::vector<int>& v, int norad) {
    if (norad <= 0) return false;
    const auto it = std::find(v.begin(), v.end(), norad);
    if (it != v.end()) { v.erase(it); return false; }
    v.push_back(norad);
    return true;
}

// "25544,57166": NORAD numbers in a setting; anything that is not a positive number and repeats are dropped
inline std::string encode(const std::vector<int>& v) {
    std::string s;
    for (int n : v) { if (!s.empty()) s += ","; s += std::to_string(n); }
    return s;
}
inline std::vector<int> decode(const std::string& s) {
    std::vector<int> v;
    std::stringstream ss(s);
    for (std::string it; std::getline(ss, it, ',');) {
        char* e = nullptr;
        const long n = std::strtol(it.c_str(), &e, 10);
        if (e != it.c_str() && *e == 0 && n > 0 && n < 10000000 && !contains(v, (int)n)) v.push_back((int)n);
    }
    return v;
}

// A pass followed by hand keeps its own "Auto record IQ" switch; an armed pass or one taken by itself saves the IQ recording only while
// "Save the IQ recording" is on (on by default; off, the pass is still tuned, followed and decoded).
inline bool recordIq(bool followedByHand, bool autoRecord, bool recordArmed) { return followedByHand ? autoRecord : recordArmed; }

// The followed satellites by name for the Advanced page: "ISS, METEOR-M2 3"; a satellite whose name is not known shows its NORAD number.
template <class NameOf> std::string names(const std::vector<int>& v, NameOf nameOf) {
    std::string s;
    for (int n : v) {
        std::string nm = nameOf(n);
        if (nm.empty()) nm = "#" + std::to_string(n);
        if (!s.empty()) s += ", ";
        s += nm;
    }
    return s;
}

}  // namespace passpick
