// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Reset this mode" (the mode's section on the left): frequency, bandwidth and sample rate back to the mode's defaults, with an Undo for
// 12 seconds above the tabs, where the note of a mode's first start is shown too.
#include "app.h"
#include "state/presets_app.h"
#include <cstdio>
#include <string>

namespace {

struct Undo {
    bool have = false;
    double until = 0;
    std::string what, family;         // the note ("Auto setup: ...") and the mode it belongs to
    dect2::presets::Preset preset;    // frequency, rate, bandwidth, gain
    RxWidthSnap width;
    bool agcOn = false;
};
Undo gUndo;

bool hasRadioRunning(const App& a) { return a.devIdx >= 0 && a.devIdx < (int)a.devices.size(); }

void snapshot(App& a, const char* what) {
    gUndo = Undo{};
    gUndo.have = true;
    gUndo.until = ImGui::GetTime() + 12;
    gUndo.what = what;
    gUndo.family = presetsapp::modeKey(a);
    gUndo.preset = presetsapp::capture(a, "undo");
    gUndo.width = rxWidthSnapshot(a);
    gUndo.agcOn = a.agcOn;
}

void doUndo(App& a) {
    if (!gUndo.have || gUndo.family != presetsapp::modeKey(a)) { gUndo.have = false; return; }
    a.agcOn = gUndo.agcOn;
    rxWidthRestore(a, gUndo.width);
    presetsapp::apply(a, gUndo.preset);
    gUndo.have = false;
}

}  // namespace

void resetThisMode(App& a) {
    if (!hasRadioRunning(a)) return;
    snapshot(a, tr("Mode reset to its defaults"));
    if (rxWidthIsCustom(a)) rxWidthReset(a);
    presetsapp::resetModeToDefaults(a);
}

void modeResetButton(App& a) {
    if (!hasRadioRunning(a)) return;
    if (ImGui::Button(tr("Reset this mode"))) resetThisMode(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Put this mode's frequency, bandwidth and sample rate back to its defaults. Other modes and your other settings stay as they are."));
}

// Above the tabs of every mode; nothing (and no empty row) while there is nothing to say.
void modeActionBar(App& a) {
    navaidFetchTick(a);
    if (gUndo.have && ImGui::GetTime() >= gUndo.until) gUndo.have = false;
    if (gUndo.have && gUndo.family == presetsapp::modeKey(a)) {
        ImGui::PushID("##modeactions");
        const std::string note = ellipsize(gUndo.what, 260 * gUi);
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr(note.c_str()));
        if (note != gUndo.what && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", gUndo.what.c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Undo"))) doUndo(a);
        ImGui::PopID();
    }
    firstStartHint(a);   // what the first Start of a mode did, with its undo
}
