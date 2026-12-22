// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Airband (#959): the saved channel lists, each a name and its channels as airbandEncode() writes them (frequency, name and the channel's
// own settings). Save, rename and delete; the names stay unique.
#pragma once
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace airlists {

using List = std::pair<std::string, std::string>;   // name, encoded channels

inline std::string trimmed(const std::string& s) {
    const size_t a = s.find_first_not_of(" \t"), b = s.find_last_not_of(" \t");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

inline int find(const std::vector<List>& v, const std::string& name) {
    for (size_t i = 0; i < v.size(); i++) if (v[i].first == name) return (int)i;
    return -1;
}

// Saves the channels under the name: a list of the same name is replaced, otherwise one is added. The index, or -1 for an empty name.
inline int save(std::vector<List>& v, const std::string& name, const std::string& enc) {
    const std::string n = trimmed(name);
    if (n.empty()) return -1;
    const int i = find(v, n);
    if (i >= 0) { v[(size_t)i].second = enc; return i; }
    v.emplace_back(n, enc);
    return (int)v.size() - 1;
}

enum class RenameResult { Ok, Empty, Taken, NoList };

// Renames list i. Another list with that name already: Taken, nothing changes (renaming a list to its own name is fine).
inline RenameResult rename(std::vector<List>& v, size_t i, const std::string& name) {
    if (i >= v.size()) return RenameResult::NoList;
    const std::string n = trimmed(name);
    if (n.empty()) return RenameResult::Empty;
    const int j = find(v, n);
    if (j >= 0 && (size_t)j != i) return RenameResult::Taken;
    v[i].first = n;
    return RenameResult::Ok;
}

inline bool remove(std::vector<List>& v, size_t i) {
    if (i >= v.size()) return false;
    v.erase(v.begin() + (std::ptrdiff_t)i);
    return true;
}

}  // namespace airlists
