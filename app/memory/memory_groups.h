// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The group tree of the Memory panel without its drawing: the rows with their counts, what "Scan group" covers, what a rename, a move or a delete
// of a group changes and how it is undone, and the remembered folds as text. Pure: tests/channels/test_group_path.cpp.
#pragma once
#include "dect2/channels/group_path.h"
#include "dect2/channels/memory_bank.h"
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace memgroups {
namespace gp = dect2::grouppath;

struct Row { gp::Node node; std::vector<size_t> own; int total = 0; };   // own: the memories right in it (indexes into bank.all()); total: with every group below it

// the tree over the memories shown (v: indexes into bank.all(), in the order of the table)
inline std::vector<Row> rows(const dect2::MemoryBank& b, const std::vector<size_t>& v) {
    std::map<std::string, std::vector<size_t>> by;
    std::vector<std::string> order;
    for (size_t i : v) { auto& o = by[b.all()[i].group]; if (o.empty()) order.push_back(b.all()[i].group); o.push_back(i); }
    std::vector<Row> out;
    std::vector<size_t> up;   // the open parents of the row
    for (gp::Node& n : gp::tree(order)) {
        Row r; r.node = std::move(n);
        const auto it = by.find(r.node.path);
        if (it != by.end()) r.own = std::move(it->second);
        up.resize((size_t)r.node.depth);
        for (size_t p : up) out[p].total += (int)r.own.size();
        r.total = (int)r.own.size();
        up.push_back(out.size());
        out.push_back(std::move(r));
    }
    return out;
}

// "Scan group": the memories of the group and of every group below it that have a frequency and a mode this program has, in the bank's order
template <class HasMode> std::vector<size_t> scanMembers(const dect2::MemoryBank& b, const std::string& group, HasMode hasMode) {
    std::vector<size_t> v;
    for (size_t i = 0; i < b.size(); i++) {
        const dect2::Memory& m = b.all()[i];
        if (m.freqHz && !m.mode.empty() && gp::isUnder(m.group, group) && hasMode(m.mode)) v.push_back(i);
    }
    return v;
}

// what brings back a delete (the memories and their places) or a move (the group each memory had)
struct Undo {
    std::vector<std::pair<size_t, dect2::Memory>> removed;   // by place, lowest first
    std::vector<std::pair<uint64_t, std::string>> groups;
    bool empty() const { return removed.empty() && groups.empty(); }
};
inline Undo groupsOf(const dect2::MemoryBank& b, const std::string& group) {
    Undo u;
    for (const dect2::Memory& m : b.all()) if (gp::isUnder(m.group, group)) u.groups.emplace_back(m.id, m.group);
    return u;
}
inline Undo removeGroup(dect2::MemoryBank& b, const std::string& group) {
    Undo u;
    if (group.empty()) return u;
    for (size_t i = 0; i < b.size(); i++) if (gp::isUnder(b.all()[i].group, group)) u.removed.emplace_back(i, b.all()[i]);
    for (size_t k = u.removed.size(); k-- > 0;) b.remove(u.removed[k].second.id);
    return u;
}
inline void undo(dect2::MemoryBank& b, const Undo& u) {
    for (const auto& r : u.removed) b.restore(r.second, r.first);
    for (const auto& g : u.groups) if (dect2::Memory* m = b.find(g.first)) m->group = g.second;
}

// the folded groups as one line of the settings: each name after a "|"; "|", "%" and control characters as %XX
inline std::string foldsText(const std::set<std::string>& f) {
    std::string o;
    for (const std::string& n : f) {
        o += '|';
        for (char c : n) {
            if (c == '|' || c == '%' || (unsigned char)c < 32) { char h[4]; std::snprintf(h, sizeof h, "%%%02X", (unsigned)(unsigned char)c); o += h; }
            else o += c;
        }
    }
    return o;
}
inline std::set<std::string> foldsParse(const std::string& t) {
    std::set<std::string> f;
    std::string cur;
    for (size_t i = 0; i < t.size(); i++) {
        if (t[i] == '|') { if (i) f.insert(cur); cur.clear(); }
        else if (t[i] == '%' && i + 2 < t.size()) { cur += (char)std::strtol(t.substr(i + 1, 2).c_str(), nullptr, 16); i += 2; }
        else cur += t[i];
    }
    if (!t.empty()) f.insert(cur);
    return f;
}

}  // namespace memgroups
