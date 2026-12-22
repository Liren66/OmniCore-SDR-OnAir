// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "scan_view.h"
#include "../app.h"
#include "log_tab.h"
#include "fast_scan_ui.h"
#include "../ui/view_switch.h"
#include <cstdlib>

bool& scanViewFlag() {
    static bool v = getenv("DECT2_SCANVIEW") != nullptr;
    return v;
}

void huntTab(App& a);   // hunt_tab.cpp
void channelsTab(App& a);   // channels_tab.cpp
void radiosTab(App& a);   // radios_tab.cpp
void listsTab(App& a);   // lists_tab.cpp

static int gWant = -1;   // the tab to bring to the front

void scanViewOpen(ScanTab t) { gWant = (int)t; setView(View::Scan); }

void scanPanel(App& a) {
    if (!ImGui::BeginTabBar("##scantabs")) return;
    struct Tab { ScanTab id; const char* name; void (*fn)(App&); };
    const Tab tabs[] = {
        {ScanTab::Sweep, tr("Sweep"), [](App& x) { fastscanui::controls(x); fastscanui::body(x); }},   // the plain sweep: spectrum, waterfall and every signal, never stops
        {ScanTab::Hunt, tr("Hunt"), huntTab}, {ScanTab::Memories, tr("Memories"), memoryScanTab}, {ScanTab::Survey, tr("Survey"), surveyTab},
        {ScanTab::Channels, tr("Channels"), channelsTab}, {ScanTab::Radios, tr("Radios"), radiosTab}, {ScanTab::Lists, tr("Lists"), listsTab},
        {ScanTab::Log, tr("Log"), logTab}};
    for (const Tab& t : tabs)
        if (ImGui::BeginTabItem(t.name, nullptr, gWant == (int)t.id ? ImGuiTabItemFlags_SetSelected : 0)) { t.fn(a); ImGui::EndTabItem(); }
    gWant = -1;
    ImGui::EndTabBar();
}
