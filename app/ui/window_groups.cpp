// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "window_groups.h"
#include "../app.h"
#include "ui_common.h"
#include "../i18n/i18n.h"
#include <map>

namespace {

struct Tab { const char* label; bool App::* flag; };
struct Group { const char* title; float w, h; std::vector<Tab> tabs; };

const Group& group(WinGroup g) {
    static const Group t[(int)WinGroup::Count] = {
        {N_("Frequencies"), 860, 520, {{N_("Memory"), &App::memoryOpen}, {N_("Known frequencies"), &App::freqOpen}, {N_("Satellites"), &App::satnogsOpen}}},
        {N_("Alerts"), 980, 620, {{N_("Watchlists"), &App::watchlistOpen}, {N_("Automations"), &App::automationOpen},
                                  {N_("Record on decode"), &App::triggerOpen}, {N_("Scan hits"), &App::scanAlertsOpen}}},
        {N_("Recordings"), 1100, 680, {{N_("Recordings"), &App::recmgrOpen}, {N_("Schedule"), &App::schedulerOpen}, {N_("Images"), &App::galleryOpen}}},
        {N_("Messages"), 980, 620, {{N_("Messages"), &App::msgdbOpen}, {N_("Search everything heard"), &App::heardOpen}}},
        {N_("Signals in view"), 1180, 560, {{N_("Everything in view"), &App::wideAllOpen}, {N_("Conversations"), &App::ssbConvOpen}}},
        {N_("Signal Lab"), 900, 700, {{N_("Signal Lab"), &App::signallabOpen}, {N_("Protocol lab"), &App::protolabOpen}}},
        {N_("Data and backup"), 1000, 660, {{N_("Datasets"), &App::datasetsOpen}, {N_("Data packs"), &App::packsOpen}, {N_("Backup and restore"), &App::backupOpen}}},
        {N_("Signal generators"), 1180, 800, {{N_("TX studio"), &App::txStudioOpen}, {N_("Digital video generator"), &App::videoGenOpen}}},
        {N_("Data feeds"), 780, 620, {{N_("Data feeds"), &App::feedsOpen}, {N_("Integrations"), &App::integrationsOpen}, {N_("Wireshark"), &App::wiresharkOpen}}},
    };
    return t[(int)g];
}

struct State {
    std::map<int, int> cur;        // per receiver: the tab in front, -1 closed
    int last = 0;                  // the tab it was last on
    int clicked = -1;              // the tab clicked in the last frame
    bool force = false;            // the tab bar has not caught up with the tab in front yet
    ImGuiContext* ctx = nullptr;   // the context the tabs were last drawn in (the window can be popped out)
    int drawn = -1;                // the frame the window was last drawn in
};
State gState[(int)WinGroup::Count];

int front(const App& a, const Group& g) {
    for (size_t i = 0; i < g.tabs.size(); i++) if (a.*g.tabs[i].flag) return (int)i;
    return -1;
}

bool groupOf(bool App::* flag, WinGroup& out) {
    for (int k = 0; k < (int)WinGroup::Count; k++)
        for (const Tab& t : group((WinGroup)k).tabs) if (t.flag == flag) { out = (WinGroup)k; return true; }
    return false;
}

}  // namespace

void windowGroupsTick(App& a) {
    for (int k = 0; k < (int)WinGroup::Count; k++) {
        const Group& g = group((WinGroup)k);
        State& s = gState[k];
        const auto it = s.cur.find(a.rxId);
        const int was = it == s.cur.end() ? -1 : it->second;
        int want = was >= 0 && a.*g.tabs[(size_t)was].flag ? was : -1;
        for (int i = 0; i < (int)g.tabs.size(); i++) if (i != was && a.*g.tabs[(size_t)i].flag) want = i;   // newly asked for
        if (want >= 0 && s.clicked >= 0) want = s.clicked;
        s.clicked = -1;
        for (int i = 0; i < (int)g.tabs.size(); i++) a.*g.tabs[(size_t)i].flag = i == want;
        if (want != was) { s.cur[a.rxId] = want; s.force = true; }
        if (want >= 0) s.last = want;
    }
}

bool windowGroupOpen(const App& a, WinGroup g) { return front(a, group(g)) >= 0; }

void windowGroupShow(App& a, WinGroup g, bool open) {
    const Group& gr = group(g);
    if (open == windowGroupOpen(a, g)) return;
    for (const Tab& t : gr.tabs) a.*t.flag = false;
    if (open) a.*gr.tabs[(size_t)gState[(int)g].last].flag = true;
}

void windowGroupTabs(App& a, WinGroup g) {
    const Group& gr = group(g);
    State& s = gState[(int)g];
    const int cur = front(a, gr);
    if (s.ctx != ImGui::GetCurrentContext()) { s.ctx = ImGui::GetCurrentContext(); s.force = true; }
    if (!ImGui::BeginTabBar("##toolgroup", ImGuiTabBarFlags_FittingPolicyScroll)) return;
    for (int i = 0; i < (int)gr.tabs.size(); i++) {
        ImGui::PushID(i);
        const bool shown = ImGui::BeginTabItem(trw(gr.tabs[(size_t)i].label), nullptr, s.force && i == cur ? ImGuiTabItemFlags_SetSelected : 0);
        ImGui::PopID();
        if (!shown) continue;
        if (i == cur) s.force = false;
        else if (!s.force) s.clicked = i;   // the next frame shows it: its own code draws it
        ImGui::EndTabItem();
    }
    if (g == WinGroup::Frequencies && !gNoOsWindows && !frequenciesInOwnWindow()) {
        if (ImGui::TabItemButton(tr("Pop out"), ImGuiTabItemFlags_Trailing)) frequenciesSetOwnWindow(true);
        if (ImGui::IsItemHovered()) wrapTooltip(380 * gUi, tr("Pop out into a window of its own"));
    }
    ImGui::EndTabBar();
}

bool toolTabBegin(App& a, bool App::* flag) {
    WinGroup g = WinGroup::Frequencies;
    if (!groupOf(flag, g)) return ImGui::Begin("###toolgroup", &(a.*flag));   // not in a group: a plain window
    const Group& gr = group(g);
    State& s = gState[(int)g];
    const bool second = s.drawn == ImGui::GetFrameCount();   // a flag set after the tick: its tab comes to the front on the next frame
    s.drawn = ImGui::GetFrameCount();
    firstWindowSize(gr.w * gUi, gr.h * gUi);
    const bool body = ImGui::Begin(trw(gr.title), second ? nullptr : &(a.*flag));
    if (second || !body) return false;
    windowGroupTabs(a, g);
    return true;
}
