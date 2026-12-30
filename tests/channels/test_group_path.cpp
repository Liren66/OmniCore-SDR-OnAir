// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sub-groups of the memory bank: the path logic (group_path.h), the tree, "Scan group", rename / delete / undo and the folds (app/memory/memory_groups.h),
// the group filters, and a path through every file format.
#include "../../app/memory/bookmarks_logic.h"
#include "../../app/memory/memory_groups.h"
#include "../../app/scan/scan_plan.h"
#include "dect2/channels/memory_formats.h"
#include <cstdio>

using namespace dect2;
namespace gp = dect2::grouppath;
using V = std::vector<std::string>;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static std::string joined(const V& v) { std::string s; for (const auto& x : v) s += (s.empty() ? "" : "/") + x; return s; }
static uint64_t put(MemoryBank& b, uint64_t hz, const std::string& group, const char* mode = "fm") {
    Memory m; m.freqHz = hz; m.name = "n" + std::to_string(hz); m.mode = mode; m.group = group;
    return b.add(m).id;
}
static V paths(const V& in) { V o; for (const auto& n : gp::tree(in)) o.push_back(n.path); return o; }

static void pathLogic() {
    CHECK(gp::split("Public Safety/City/System") == (V{"Public Safety", "City", "System"}));
    CHECK(gp::split("Airband") == V{"Airband"});
    CHECK(gp::split("").empty());
    for (const char* plain : {"Fire / EMS", "Fire/ EMS", "Fire /EMS", "A//B", "/A", "A/", "/", "//", " / "}) CHECK(gp::split(plain) == V{plain});   // no empty level, nothing cut
    for (const char* any : {"VHF/UHF", "a/b//c/d", "/a/b/", "Fire / EMS/City", " x/y ", "é/ü"}) CHECK(joined(gp::split(any)) == any);
    CHECK(gp::parent("A/B/C") == "A/B" && gp::leaf("A/B/C") == "C" && gp::parent("A").empty() && gp::leaf("Fire / EMS") == "Fire / EMS");

    CHECK(gp::isUnder("A", "A") && gp::isUnder("A/B/C", "A") && gp::isUnder("A/B/C", "A/B"));
    CHECK(!gp::isUnder("AB", "A") && !gp::isUnder("AB/C", "A") && !gp::isUnder("A", "A/B") && !gp::isUnder("A / B", "A") && !gp::isUnder("A//B", "A"));
    CHECK(gp::isUnder("", "") && !gp::isUnder("A", "") && !gp::isUnder("", "A"));

    CHECK(gp::renamed("A/B", "A", "X/Y") == "X/Y/B" && gp::renamed("A", "A", "X") == "X" && gp::renamed("AB", "A", "X") == "AB" && gp::renamed("AB/C", "A", "X") == "AB/C");
    CHECK(gp::canRename({"A", "A/B", "AB"}, "A", "X") && !gp::canRename({"A", "AB"}, "A", "AB") && !gp::canRename({"A", "P/Q"}, "A", "P"));
    CHECK(gp::canRename({"A", "A/B"}, "A", "A/X") && !gp::canRename({"A"}, "A", "") && !gp::canRename({"A"}, "A", "A"));
    CHECK(!gp::canRename({"A", "A/B"}, "A", "X/") && gp::canRename({"A"}, "A", "X/"));   // "X//B" would no longer be below it

    CHECK(gp::movedTo("A/B", "C") == "C/B" && gp::movedTo("A/B", "") == "B" && gp::movedTo("Fire / EMS", "C") == "C/Fire / EMS");
    CHECK(gp::movedTo("A", "A").empty() && gp::movedTo("A", "A/B").empty() && gp::movedTo("A/B", "A").empty() && gp::movedTo("A", "").empty() && gp::movedTo("A", "C/").empty());

    CHECK(paths({"Z", "A/B/C", "", "Z/1", "A"}) == (V{"Z", "Z/1", "A", "A/B", "A/B/C", ""}));   // parents first, no group last
    CHECK(gp::tree({"A/B/C"})[2].depth == 2 && gp::tree({"A/B/C"})[2].label == "C");
}

static void treeAndScan() {
    MemoryBank b;
    put(b, 1, "A"); put(b, 2, "A/B"); put(b, 3, "AB"); put(b, 4, ""); put(b, 5, "A/B/C"); put(b, 6, "A", ""); put(b, 7, "A/B", "gone"); put(b, 8, "A / B"); put(b, 9, "P/Q");
    std::vector<size_t> all;
    for (size_t i = 0; i < b.size(); i++) all.push_back(i);
    const std::vector<memgroups::Row> r = memgroups::rows(b, all);
    CHECK(r.size() == 8 && r[0].node.path == "A" && r[0].total == 5 && r[0].own == (std::vector<size_t>{0, 5}));
    CHECK(r[1].node.path == "A/B" && r[1].total == 3 && r[2].node.path == "A/B/C" && r[2].total == 1 && r[3].node.path == "AB" && r[3].total == 1);
    CHECK(r[5].node.path == "P" && r[5].own.empty() && r[5].total == 1 && r[7].node.path.empty() && r[7].total == 1);

    auto has = [](const std::string& k) { return k == "fm"; };
    CHECK(memgroups::scanMembers(b, "A", has) == (std::vector<size_t>{0, 1, 4}));   // its own and every group below; not AB, "A / B", a memory without a mode or with an unknown one
    CHECK(memgroups::scanMembers(b, "A/B", has) == (std::vector<size_t>{1, 4}) && memgroups::scanMembers(b, "P", has) == std::vector<size_t>{8});
    CHECK(memgroups::scanMembers(b, "", has) == std::vector<size_t>{3} && memgroups::scanMembers(b, "nope", has).empty());

    MemoryQuery q; q.group = "a";   // the filters: a parent holds its children
    CHECK(b.search(q).size() == 5);
    CHECK(bookmarks::list(b, "P").size() == 1 && bookmarks::validGroup(b, "P") == "P" && bookmarks::validGroup(b, "Q").empty());
    scanplan::Params p; p.scope = scanplan::Scope::Group; p.group = "A";
    scanplan::Row row; row.mhz = 1; row.group = "A/B";
    CHECK(scanplan::inScope(row, p)); row.group = "AB"; CHECK(!scanplan::inScope(row, p));
}

static void editAndUndo() {
    MemoryBank b;
    put(b, 1, "A"); put(b, 2, "AB"); put(b, 3, "A/B"); put(b, 4, "C"); put(b, 5, "A/B/D");
    const std::string before = b.toJson();
    ListSet l; l.sync(b); l.setEnabled("A/B", false);
    memgroups::Undo u = memgroups::groupsOf(b, "A");
    CHECK(!l.rename(b, "A", "C") && !l.rename(b, "A", "AB") && b.toJson() == before);
    CHECK(l.rename(b, "A", "C/X"));
    CHECK(b.all()[0].group == "C/X" && b.all()[1].group == "AB" && b.all()[2].group == "C/X/B" && b.all()[3].group == "C" && b.all()[4].group == "C/X/B/D");
    CHECK(!l.enabled("C/X/B") && l.enabled("C/X"));
    memgroups::undo(b, u);
    CHECK(b.toJson() == before);
    u = memgroups::removeGroup(b, "A");
    CHECK(u.removed.size() == 3 && b.size() == 2 && b.all()[0].group == "AB" && b.all()[1].group == "C");
    memgroups::undo(b, u);
    CHECK(b.toJson() == before && memgroups::removeGroup(b, "").empty());
    const std::set<std::string> f{"", "A/B", "50 % | x", "tab\there"};
    CHECK(memgroups::foldsParse(memgroups::foldsText(f)) == f && memgroups::foldsParse(memgroups::foldsText({""})) == std::set<std::string>{""} && memgroups::foldsParse("").empty());
}

static void files() {
    const V names{"Public Safety/City/System", "Fire / EMS", "VHF/UHF", "A//B", "A/", "/A", "Plain", "Public Safety"};
    MemoryBank b;
    for (size_t i = 0; i < names.size(); i++) put(b, 100000000 + i * 25000, names[i]);
    for (ListFormat f : {ListFormat::OnAirJson, ListFormat::OnAirCsv, ListFormat::SdrppJson, ListFormat::SdrSharpXml, ListFormat::SdrCsv}) {
        MemoryLoadReport rep;
        const std::vector<Memory> v = parseList(writeList(b.all(), f), f, rep);
        size_t ok = 0;
        for (const Memory& m : v) { const size_t i = (size_t)((m.freqHz - 100000000) / 25000); ok += i < names.size() && m.group == names[i]; }
        if (ok != names.size() || v.size() != names.size()) { failures++; std::printf("FAIL %s: %zu of %zu names came back\n", listFormatName(f), ok, names.size()); }
    }
    {   // CHIRP has no group column: the file still reads, and the group typed at the import may be a path
        MemoryLoadReport rep;
        const std::vector<Memory> v = parseList(writeList(b.all(), ListFormat::ChirpCsv), ListFormat::ChirpCsv, rep, "Radio/Bank 1");
        CHECK(v.size() == names.size() && v[0].group == "Radio/Bank 1");
    }
    MemoryBank c;
    CHECK(c.fromJson(b.toJson()).ok && c.toJson() == b.toJson());
}

int main() {
    pathLogic(); treeAndScan(); editAndUndo(); files();
    std::printf("%s (%d failures)\n", failures ? "FAILED" : "ok", failures);
    return failures ? 1 : 0;
}
