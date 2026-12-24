// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "view_switch_ui.h"
#include "view_switch.h"
#include "theme.h"
#include "kit/theme_tokens.h"
#include "kit/anim.h"
#include "../i18n/i18n.h"
#include <algorithm>
#include <cmath>

float drawViewSwitch(bool transmitting, float totalW, float rowH) {
    const char* const names[4] = {tr("Receive"), tr("Transmit"), tr("Ham"), tr("Scan")};
    const kit::Tokens& t = kit::tokens();
    const float h = rowH > 0 ? rowH : ImGui::GetFrameHeight(), pad = 12 * gUi;
    const int cur = (int)currentView();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    float at[5] = {0};   // each word's place; the last: the width of all
    for (int i = 0; i < 4; i++) at[i + 1] = at[i] + std::floor(totalW > 0 ? totalW / 4 : ImGui::CalcTextSize(names[i]).x + 2 * pad);
    // the fill of the view that is open slides to the one that is picked
    const float s0 = anim::slide(ImGui::GetID("##vs0"), at[cur]), s1 = anim::slide(ImGui::GetID("##vs1"), at[cur + 1]);
    dl->AddRectFilled(ImVec2(o.x + s0, o.y), ImVec2(o.x + s1, o.y + h), kit::u32(t.bg3));
    for (int i = 0; i < 4; i++) {
        const ImVec2 ts = ImGui::CalcTextSize(names[i]);
        const float w = at[i + 1] - at[i];
        const ImVec2 p(o.x + at[i], o.y), p1(p.x + w, o.y + h);
        ImGui::SetCursorScreenPos(p);
        ImGui::PushID(i);
        const bool clicked = ImGui::InvisibleButton(names[i], ImVec2(w, h));   // the name is for the screen reader (#667)
        const bool hot = ImGui::IsItemHovered();
        if (hot) ImGui::SetTooltip("%s", tr("Receive (RX), transmit (TX), Ham (amateur operation with a rig: FT8 / FT4 / FT2 contacts, log) or Scan (find and follow channels). The transmitter has its own radio, so a receiver can keep receiving while you transmit."));
        if (clicked) setView((View)i);
        const bool sel = i == cur, air = i == 1 && transmitting;
        const ImU32 rest = air ? kit::u32(pal::onAirFill()) : 0, fill = anim::controlCol(ImGui::GetItemID(), rest, hot && !sel && !air ? kit::u32(t.bg2) : rest, hot && !sel);
        if (fill & IM_COL32_A_MASK) dl->AddRectFilled(p, p1, fill);
        dl->AddText(ImVec2(p.x + std::floor((w - ts.x) * 0.5f), p.y + std::floor((h - ts.y) * 0.5f)), kit::u32(air ? t.error : sel ? t.text : t.textDim), names[i]);
        if (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible) dl->AddRect(p, p1, kit::u32(t.accent));
        ImGui::PopID();
    }
    return at[4];
}
