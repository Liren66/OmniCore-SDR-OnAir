// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sub-groups of the memory bank: a group's name may be a path, "Public Safety/City/System". The name stays one string in every file; nothing here ever
// changes a name that is only read. A "/" separates two levels when a character that is neither a blank nor a "/" stands on both sides of it, so there
// is no empty level, and "Fire / EMS", "A//B", "/A" and "A/" are plain names. Pure: tests/channels/test_group_path.cpp.
#pragma once
#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace dect2::grouppath {

inline bool separatorAt(const std::string& p, size_t i) {
    auto solid = [](char c) { return c != '/' && c != ' ' && c != '\t'; };
    return i > 0 && i + 1 < p.size() && p[i] == '/' && solid(p[i - 1]) && solid(p[i + 1]);
}

// the levels; joined with "/" they are the name again, byte for byte. An empty name has none.
inline std::vector<std::string> split(const std::string& p) {
    std::vector<std::string> v;
    size_t a = 0;
    for (size_t i = 0; i < p.size(); i++) if (separatorAt(p, i)) { v.push_back(p.substr(a, i - a)); a = i + 1; }
    if (!p.empty()) v.push_back(p.substr(a));
    return v;
}
inline std::string parent(const std::string& p) {   // "" for a name of one level
    for (size_t i = p.size(); i-- > 0;) if (separatorAt(p, i)) return p.substr(0, i);
    return std::string();
}
inline std::string leaf(const std::string& p) { const std::string up = parent(p); return up.empty() ? p : p.substr(up.size() + 1); }

// p is the group itself or below it. The empty group ("no group") holds only itself.
inline bool isUnder(const std::string& p, const std::string& group) {
    if (p == group) return true;
    return !group.empty() && p.size() > group.size() && p.compare(0, group.size(), group) == 0 && separatorAt(p, group.size());
}
// p after its group `from` became `to`; a name outside `from` comes back as it is
inline std::string renamed(const std::string& p, const std::string& from, const std::string& to) { return !from.empty() && isUnder(p, from) ? to + p.substr(from.size()) : p; }

// where group p lands when it is dropped on target ("" = the top level); "" when it cannot go there (onto itself, below itself, or where it is)
inline std::string movedTo(const std::string& p, const std::string& target) {
    if (p.empty() || (!target.empty() && isUnder(target, p))) return std::string();
    const std::string to = target.empty() ? leaf(p) : target + "/" + leaf(p);
    return to == p || !isUnder(to, target.empty() ? to : target) ? std::string() : to;
}

// `from` may become `to`: `to` is no group (or parent) that stays behind, and the groups below `from` stay below it
inline bool canRename(const std::vector<std::string>& groups, const std::string& from, const std::string& to) {
    if (from.empty() || to.empty() || from == to) return false;
    for (const std::string& g : groups) {
        if (!isUnder(g, from)) { if (isUnder(g, to)) return false; }
        else if (!isUnder(renamed(g, from, to), to)) return false;
    }
    return true;
}

struct Node { std::string path, label; int depth = 0; };
// every group and every parent of one, parents before their children, else in the order given; the empty group is last
inline std::vector<Node> tree(const std::vector<std::string>& groups) {
    std::map<std::string, std::vector<std::string>> kids;   // by parent; "" holds the top level
    std::set<std::string> seen;
    bool none = false;
    for (const std::string& g : groups) {
        if (g.empty()) { none = true; continue; }
        for (std::string p = g; !p.empty() && seen.insert(p).second; p = parent(p)) kids[parent(p)].push_back(p);
    }
    std::vector<Node> out, todo;
    auto push = [&](const std::string& p, int depth) {
        const auto it = kids.find(p);
        if (it != kids.end()) for (size_t i = it->second.size(); i-- > 0;) todo.push_back({it->second[i], leaf(it->second[i]), depth});
    };
    push("", 0);
    while (!todo.empty()) { const Node n = todo.back(); todo.pop_back(); out.push_back(n); push(n.path, n.depth + 1); }
    if (none) out.push_back(Node());
    return out;
}

} // namespace dect2::grouppath
