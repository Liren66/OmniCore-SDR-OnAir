// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Notices (kit.h): a strip above the status line that the shell keeps free while a notice wants it, one row per notice. A notice asks with
// noticeSlot() every frame it is shown; the shell reserves the rows the notices of the last frame asked for, so a new notice is drawn from
// its second frame on (one frame later than before, never over a plot). The rows keep the order in which the notices asked.
#include "kit.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace kit {
namespace {
std::vector<ImGuiID> gAsked, gRows;   // this frame's notices, the last frame's (the rows of the strip now)
std::vector<std::string> gAskedNames, gRowNames;
int gRolled = -1, gPlaced = -100;
ImVec2 gMin(0, 0);
float gWidth = 0;

void roll() {
    const int f = ImGui::GetFrameCount();
    if (gRolled == f) return;
    gRolled = f;
    gRows.swap(gAsked);
    gAsked.clear();
    gRowNames.swap(gAskedNames);
    gAskedNames.clear();
}
float rowH() { return std::ceil(ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().WindowPadding.y); }   // one line of controls in the window's padding
}   // namespace

float noticeStripHeight() { roll(); return (float)std::min<size_t>(gRows.size(), 3) * rowH(); }

void noticeStripAt(ImVec2 min, float width) {
    roll();
    gMin = min; gWidth = width; gPlaced = ImGui::GetFrameCount();
    // a notice first shown before the main window was made would sit behind it: the notices stay in front of the window they sit in
    for (const std::string& n : gRowNames) if (ImGuiWindow* w = ImGui::FindWindowByName(n.c_str())) ImGui::BringWindowToDisplayFront(w);
}

ImGuiWindowFlags noticeSlot(const char* id) {
    roll();
    const ImGuiID key = ImGui::GetID(id);
    if (std::find(gAsked.begin(), gAsked.end(), key) == gAsked.end()) { gAsked.push_back(key); gAskedNames.push_back(id); }
    const ImGuiWindowFlags base = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;
    if (gPlaced < ImGui::GetFrameCount() - 1) {   // no strip laid out (the touch interface, the workspace canvas): the bottom right corner, as before
        const ImGuiViewport* v = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(v->WorkPos.x + v->WorkSize.x - px(12), v->WorkPos.y + v->WorkSize.y - px(40)), ImGuiCond_Always, ImVec2(1, 1));
        return base | ImGuiWindowFlags_AlwaysAutoResize;
    }
    const auto it = std::find(gRows.begin(), gRows.end(), key);
    const int row = it == gRows.end() ? -1 : (int)(it - gRows.begin());
    if (row < 0 || row >= 3) {   // its row is reserved from the next frame on (or there are more than three): not shown yet
        ImGui::SetNextWindowPos(ImVec2(-10000, -10000), ImGuiCond_Always);
        return base | ImGuiWindowFlags_NoInputs;
    }
    ImGui::SetNextWindowPos(ImVec2(gMin.x, gMin.y + row * rowH()), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(gWidth, rowH()), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(1.f);
    return base | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoBringToFrontOnFocus;
}

}   // namespace kit
