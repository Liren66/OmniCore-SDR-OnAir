// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// A whole number for a limit that acts at once (it deletes clips, files or rows): what is typed is applied when the typing is done (Enter,
// Tab, a click elsewhere), so typing 25 never passes through 2 and deletes down to two clips. The - and + buttons apply at once.
// Only ImGui is needed (tests/app/test_input_done.cpp drives it headless).
#pragma once
#include "imgui.h"
#include <algorithm>

namespace kit {

// Returns true when *v changed; the new value is clamped to lo .. hi.
inline bool inputIntDone(const char* label, int* v, int lo = 0, int hi = 2000000000, int step = 1, int stepFast = 100) {
    ImGuiStorage* st = ImGui::GetStateStorage();
    const ImGuiID id = ImGui::GetID(label), typingId = id ^ 0x2545F491u;
    int tmp = st->GetBool(typingId, false) ? st->GetInt(id, *v) : *v;   // while typing: the number typed so far, not applied yet
    const bool changed = ImGui::InputInt(label, &tmp, step, stepFast);
    const bool active = ImGui::IsItemActive();
    const bool done = ImGui::IsItemDeactivatedAfterEdit() || (changed && !active);   // the field was left after typing, or a - / + click
    st->SetBool(typingId, active);
    st->SetInt(id, tmp);
    if (!done) return false;
    tmp = std::clamp(tmp, lo, hi);
    if (tmp == *v) return false;
    *v = tmp;
    return true;
}

} // namespace kit
