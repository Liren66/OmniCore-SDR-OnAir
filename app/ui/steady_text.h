// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "imgui.h"

// A message that comes and goes above controls: its place always has the same height, so nothing below it moves when it appears, changes or
// ends. Text longer than the place scrolls inside it. Returns whether the pointer is over the text.
inline bool steadyText(const char* id, int lines, const ImVec4& colour, const char* text) {
    bool hovered = false;
    if (ImGui::BeginChild(id, ImVec2(0, (float)lines * ImGui::GetTextLineHeight() + (float)(lines - 1) * ImGui::GetStyle().ItemSpacing.y), ImGuiChildFlags_None,
                          ImGuiWindowFlags_NoSavedSettings) && text[0]) {
        ImGui::PushTextWrapPos(0);
        ImGui::TextColored(colour, "%s", text);
        ImGui::PopTextWrapPos();
        hovered = ImGui::IsItemHovered();
    }
    ImGui::EndChild();
    return hovered;
}
