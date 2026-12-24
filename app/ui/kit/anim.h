// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The interface's movement (5.5): sections slide open and closed, pop-ups, menus and panels fade in (pop-ups and menus fade out too), meters
// glide to a new value. Short (120-160 ms) and by the frame's real duration (anim_logic.h). Nothing moves with Settings > Accessibility >
// Reduce motion, in --shot runs or in the click-through test: the pictures stay the same from run to run. While something moves, busy()
// keeps the frame loop drawing (frame_pace.h); when nothing moves no frame is spent on it.
#pragma once
#include "imgui.h"

struct ImDrawData;

namespace anim {

bool on();                       // the interface moves now
void setStill(bool still);       // main: --shot and the click-through test
void setReduced(bool reduced);   // Settings > Accessibility > Reduce motion (settings_apply.cpp)

// a value that glides toward target (time constant tau; ~95 % after 3 tau). The same id keeps its value from frame to frame.
float glide(ImGuiID id, float target, float tau = 0.045f, float eps = 0.002f);

// the same for something a click moves (a switch's knob, a selection that slides): it keeps the frames coming until it is there
float slide(ImGuiID id, float target, float tau = 0.045f, float eps = 0.4f);
// a colour that fades to a new one when it changes (a lamp, the fill of a selected button)
ImVec4 colour(ImGuiID id, const ImVec4& target, float seconds = 0.16f);
// a control's fill: from `base` to `target` quickly while hot (hovered, held), back to it slower. Dear ImGui's own controls use it too (ImGuiFadeHook)
ImU32 controlCol(ImGuiID id, ImU32 base, ImU32 target, bool hot);
// 0 .. 1 for a drawing that changes its shape with a state (the record button's dot and square)
float state(ImGuiID id, bool on, float seconds = 0.14f);
// right after Begin / BeginChild: this window fades in by itself whenever it was not there the frame before (a view that takes the place of another)
void fadeThisWindow();

// the frames of the whole app, counted by frameBegin(): what a movement remembers is dated by it. A window of its own (own_window.cpp) has its own
// Dear ImGui context and frame count, which starts at 0 when it opens and stands still while it is minimised
int tick();

// typo::collapsingHeader: call sectionGap() just before the header is drawn and sectionOpen() just after with ImGui's open state.
// sectionOpen() returns whether the section's body is to be drawn: also while it slides shut.
void sectionGap();
bool sectionOpen(ImGuiID id, bool open);
bool sectionIsOpen();            // the open state behind the last sectionOpen(): false from the click on, while the body still slides shut
// A section whose open state the caller keeps (saved between runs): `header` draws it and returns whether its body is drawn, as this does.
// Never keep that answer: it is still true in the frames the body slides shut, and forced on the header again it opens it for good (#1044).
template <class Header> bool keptSection(bool& open, Header header) {
    ImGui::SetNextItemOpen(open, ImGuiCond_Always);
    const bool body = header();
    open = sectionIsOpen();
    return body;
}

void moving();                   // the caller moves something of its own: keep drawing
bool busy();                     // something moved in the last frame
void frameBegin();               // main, after ImGui::NewFrame()
void shutdown();                   // main, before ImGui::DestroyContext(): the kept copies of pop-ups belong to the context
void afterRender(ImDrawData* dd);   // main, after ImGui::Render() and before the colours are turned (Light, High contrast)

}   // namespace anim
