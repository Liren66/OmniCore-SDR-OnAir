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

// typo::collapsingHeader: call sectionGap() just before the header is drawn and sectionOpen() just after with ImGui's open state.
// sectionOpen() returns whether the section's body is to be drawn: also while it slides shut.
void sectionGap();
bool sectionOpen(ImGuiID id, bool open);

bool busy();                     // something moved in the last frame
void frameBegin();               // main, after ImGui::NewFrame()
void shutdown();                   // main, before ImGui::DestroyContext(): the kept copies of pop-ups belong to the context
void afterRender(ImDrawData* dd);   // main, after ImGui::Render() and before the colours are turned (Light, High contrast)

}   // namespace anim
