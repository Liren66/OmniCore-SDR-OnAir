// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #1000: undo and redo of the frequency, the mode and this receiver's settings. The history is undo_history.h; this file takes a snapshot a few
// times a second (the mode, the frequency, prefsUndoSnapshot), reads the keys (Settings > Keyboard and mouse: Ctrl+Z, Ctrl+Shift+Z or Ctrl+Y;
// Cmd on macOS), and puts a state back the way the user would: the mode through selectMode (the mode list's path), then the settings, then the
// frequency through tuneFreq. Each receiver has its own history. The Transmit view is left alone (its mode list is the transmitter's).
#include "../app.h"
#include "../ui/input_map.h"
#include "../ui/view_switch.h"
#include "undo_history.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace {

std::map<int, undohist::History> gHist;   // per receiver (App::rxId)
std::map<int, undohist::State> gSeen;     // the last snapshot of each, for the menu and the buttons (they draw every frame)
undohist::History& hist(const App& a) { return gHist[a.rxId]; }

undohist::State snapshot(const App& a) {
    undohist::State s;
    s.family = a.family;
    s.sub = curSub(a) ? a.sub : 0;
    s.freqMhz = a.freqMhz;
    s.settings = prefsUndoSnapshot(a);
    return s;
}

const char* modeNameOf(int family, int sub) {
    for (int i = 0; i < kNumModes; i++) {
        const ModeDef& m = kModes[i];
        if (m.family != family) continue;
        if (sub ? (m.subId && subIndexOf(m.subId) == sub) : true) return m.name;
    }
    return "?";
}

// "FM, 100.0000 MHz" and what the step changes, for the menu and the buttons
std::string describe(const undohist::State& to, const undohist::State& from) {
    char b[200];
    snprintf(b, sizeof b, "%s, %.4f MHz", tr(modeNameOf(to.family, to.sub)), to.freqMhz);
    std::string s = b;
    const unsigned c = undohist::diff(from, to);
    std::string what;
    if (c & undohist::Mode) what += tr("mode");
    if (c & undohist::Freq) { if (!what.empty()) what += ", "; what += tr("frequency"); }
    if (c & undohist::Settings) {
        if (!what.empty()) what += ", ";
        what += tr("settings");
        const std::vector<std::string> k = undohist::changedKeys(from, to);
        std::string names;
        for (size_t i = 0; i < k.size() && i < 4; i++) names += (i ? " " : "") + k[i];
        if (k.size() > 4) names += " ...";
        if (!names.empty()) what += " (" + names + ")";
    }
    if (!what.empty()) s += "\n" + std::string(tr("Changes: ")) + what;
    return s;
}

void apply(App& a, const undohist::State& s) {
    if (s.family >= 0 && (s.family != a.family || s.sub != (curSub(a) ? a.sub : 0))) {
        int n = 0;
        const dect2::SubMode* t = dect2::subModes(n);
        selectMode(a, s.family, s.sub >= 1 && s.sub <= n ? t[s.sub - 1].id : nullptr);
    }
    prefsUndoRestore(a, s.settings);
    tuneFreq(a, s.freqMhz);   // also hands the restored gains and filter to a running radio
    savePrefs(a);
}

double gNextLook = 0;
const undohist::State& seen(const App& a) { auto it = gSeen.find(a.rxId); if (it == gSeen.end()) it = gSeen.emplace(a.rxId, snapshot(a)).first; return it->second; }

}  // namespace

bool undoStep(App& a, bool redo) {
    if (txViewFlag()) return false;
    const double now = ImGui::GetTime();
    undohist::State out;
    const undohist::State cur = snapshot(a);
    if (!(redo ? hist(a).redo(cur, now, out) : hist(a).undo(cur, now, out))) return false;
    apply(a, out);
    gSeen[a.rxId] = out;
    a.engine.log(std::string(redo ? "redo: " : "undo: ") + modeNameOf(out.family, out.sub) + ", " + std::to_string(out.freqMhz) + " MHz");
    gNextLook = 0;
    return true;
}

void undoTick(App& a) {
    if (txViewFlag()) return;
    const double now = ImGui::GetTime();
    if (now >= gNextLook) {   // a snapshot four times a second is plenty for a person's changes and costs nothing
        gNextLook = now + 0.25;
        gSeen[a.rxId] = snapshot(a);
        hist(a).observe(gSeen[a.rxId], now);
    }
    const ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput || ImGui::IsAnyItemActive()) return;   // a text field keeps its own Ctrl+Z
    if (inputmap::scopeShown(inputmap::Scope::Ham)) return;      // the FT8 / FT4 / WSPR screen's log has its own Ctrl+Z and Ctrl+Y
    if (inputmap::pressed(inputmap::Action::Undo)) undoStep(a, false);
    else if (inputmap::pressed(inputmap::Action::Redo)) undoStep(a, true);
}

void undoMenuItems(App& a) {
    const bool tx = txViewFlag();
    const undohist::State& cur = seen(a);
    undohist::History& h = hist(a);
    const bool canU = !tx && h.canUndo(cur), canR = !tx && h.canRedo(cur);
    if (ImGui::MenuItem(tr("Undo"), inputmap::shortcut(inputmap::Action::Undo).c_str(), false, canU)) undoStep(a, false);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        if (canU && h.undoTarget()) ImGui::SetTooltip("%s %s", tr("Back to"), describe(*h.undoTarget(), cur).c_str());
        else ImGui::SetTooltip("%s", tr("Takes back the last change of frequency, mode or settings. Nothing to undo yet."));
    }
    if (ImGui::MenuItem(tr("Redo"), inputmap::shortcut(inputmap::Action::Redo).c_str(), false, canR)) undoStep(a, true);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        if (canR && h.redoTarget()) ImGui::SetTooltip("%s %s", tr("Forward to"), describe(*h.redoTarget(), cur).c_str());
        else ImGui::SetTooltip("%s", tr("Puts back what Undo took back. Nothing to redo."));
    }
}

// Two small arrows in the menu bar, after the menus (#1000 asked for them in the top bar). Returns their width.
float undoBarButtons(App& a) {
    if (txViewFlag()) return 0;
    const undohist::State& cur = seen(a);
    undohist::History& h = hist(a);
    const float sz = std::round(ImGui::GetFontSize()), w = std::round(sz * 1.5f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    float used = 0;
    for (int k = 0; k < 2; k++) {
        const bool redo = k == 1;
        const bool can = redo ? h.canRedo(cur) : h.canUndo(cur);
        ImGui::SameLine(0, k ? 2.f : 10.f);
        ImGui::PushID(k);
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const float bh = ImGui::GetFrameHeight();
        ImGui::BeginDisabled(!can);
        const bool click = ImGui::InvisibleButton("##undo", ImVec2(w, bh));
        ImGui::EndDisabled();
        const bool hov = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
        if (hov && can) dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + bh), ImGui::GetColorU32(ImGuiCol_ButtonHovered), 3.f);
        const ImU32 col = ImGui::GetColorU32(ImGuiCol_Text, can ? 0.85f : 0.3f);
        // a curved arrow: an arch over the top, its head pointing down at the left end (undo) or the right end (redo)
        const float cx = p0.x + w * 0.5f, cy = p0.y + bh * 0.6f, r = sz * 0.3f, th = std::max(1.f, std::round(sz / 10.f));
        dl->PathArcTo(ImVec2(cx, cy), r, 3.14159265f, 2.f * 3.14159265f, 16);
        dl->PathStroke(col, 0, th);
        const float hx = redo ? cx + r : cx - r, hs = r * 0.6f;
        dl->AddTriangleFilled(ImVec2(hx - hs, cy - hs * 0.1f), ImVec2(hx + hs, cy - hs * 0.1f), ImVec2(hx, cy + hs), col);
        if (click && can) undoStep(a, redo);
        if (hov) {
            const std::string keys = inputmap::shortcut(redo ? inputmap::Action::Redo : inputmap::Action::Undo);
            const char* key = keys.c_str();
            const undohist::State* tgt = redo ? h.redoTarget() : h.undoTarget();
            if (can && tgt) ImGui::SetTooltip("%s (%s)\n%s %s", tr(redo ? "Redo" : "Undo"), key, tr(redo ? "Forward to" : "Back to"), describe(*tgt, cur).c_str());
            else ImGui::SetTooltip("%s (%s)\n%s", tr(redo ? "Redo" : "Undo"), key, tr(redo ? "Nothing to redo." : "Nothing to undo yet: changes of frequency, mode and settings are kept here."));
        }
        ImGui::PopID();
        used += w + (k ? 2.f : 10.f);
    }
    return used;
}
