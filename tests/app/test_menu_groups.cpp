// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Receive / Decode / Analyse / Server / Advanced menus' table (app/ui/menu_groups.h): every tool appears exactly once, no menu is long, the search
// matches, and every top-level menu has its own Alt letter.
#include "ui/menu_groups.h"
#include <cstdio>
#include <cstring>
#include <map>
#include <set>
#include <string>
using namespace menugroups;
static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

// Removed on purpose, or the tab of another window (4.9 and 5.3, less clutter): absent from the menus.
static const char* const kRemoved[] = {"Station health", "Reception doctor", "RF fingerprint", "Scanner (highly experimental)", "Signal check", "Insights", "Voice scout",
    "SatNOGS transmitters", "Scheduler...", "Images", "Watchlists...", "Automations...", "Record on decode...", "Search everything heard", "Everything in view",
    "Conversations...", "Protocol lab...", "Datasets...", "Data packs...", "Backup and restore...", "TX studio...", "Digital video generator...", "Integrations...",
    "Wireshark...", "Plugin store...", "Show Frequencies as a tab"};

int main() {
    int n = 0;
    const ToolItem* it = toolItems(n);
    std::map<std::string, int> seen;
    std::set<int> ids;
    std::map<int, int> perMenu;
    for (int i = 0; i < n; i++) {
        seen[it[i].label]++;
        CHECK(ids.insert((int)it[i].id).second, "tool id %d used twice", (int)it[i].id);
        perMenu[(int)it[i].menu]++;
    }
    CHECK(n == (int)Tool::Count && (int)ids.size() == n, "every tool is in a menu once: %d items, %d tools", n, (int)Tool::Count);
    for (const auto& [label, times] : seen) CHECK(times == 1, "\"%s\" appears %d times in the menus", label.c_str(), times);
    for (const char* l : kRemoved) CHECK(seen[l] == 0, "\"%s\" is a tab or removed but is still in a menu", l);
    for (int m = 0; m < kNumMenus; m++) {
        CHECK(perMenu[m] >= 1 && perMenu[m] <= kMaxMenuEntries, "menu %s has %d entries", menuTitle((Menu)m), perMenu[m]);
        CHECK(*menuTitle((Menu)m), "menu %d has no title", m);
    }
    CHECK(matchesQuery("Interference hunter", "HUNT") && matchesQuery("Map", "") && !matchesQuery("Map", "zzz"), "search");
    // Alt accelerators: one letter per top-level menu, no two the same, anything else opens nothing
    CHECK(menuForAccelerator('f') == TopMenu::File && menuForAccelerator('F') == TopMenu::File, "Alt+F opens File");
    CHECK(menuForAccelerator('v') == TopMenu::View && menuForAccelerator('T') == TopMenu::Tools && menuForAccelerator('s') == TopMenu::Settings && menuForAccelerator('h') == TopMenu::Help, "Alt letters");
    { std::set<int> used; int cnt = 0;
      for (char c = 'a'; c <= 'z'; c++) { const TopMenu m = menuForAccelerator(c); if (m != TopMenu::None) { cnt++; used.insert((int)m); } }
      CHECK(cnt == 5 && (int)used.size() == 5, "five letters, five distinct menus (%d, %d)", cnt, (int)used.size()); }
    CHECK(menuForAccelerator('m') == TopMenu::None && menuForAccelerator('x') == TopMenu::None && menuForAccelerator('1') == TopMenu::None, "unknown letter");
    if (failures) { std::printf("%d failures\n", failures); return 1; }
    std::printf("menu groups OK: %d tools\n", n);
    return 0;
}
