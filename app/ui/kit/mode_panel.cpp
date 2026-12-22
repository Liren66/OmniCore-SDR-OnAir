// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Panes side by side or stacked. See mode_panel.h.
#include "mode_panel.h"
#include "mode_panel_logic.h"
#include "app.h"
#include "kit.h"
#include "ui/scale.h"
#include <vector>

namespace modepanel {

void panes(std::initializer_list<Pane> list, float minPaneWidth) {
    std::vector<const Pane*> v;
    std::vector<float> weights;
    for (const Pane& p : list) { v.push_back(&p); weights.push_back(p.weight); }
    if (v.empty()) return;
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float gap = 8 * gUi;
    const PaneLayout lay = layoutPanes(avail.x, gap, weights, minPaneWidth * gUi);
    const int n = (int)v.size();
    const int rows = (n + lay.perRow - 1) / lay.perRow;
    float minH = 0;
    for (const Pane* p : v) minH = std::max(minH, p->minHeight);
    const float rowH = std::max(minH * gUi, (avail.y - gap * (float)(rows - 1)) / (float)rows);
    for (int i = 0; i < n; i++) {
        if (i % lay.perRow) ImGui::SameLine(0, gap);
        ImGui::BeginChild(v[i]->id, ImVec2(lay.widths[(size_t)i], rowH), ImGuiChildFlags_None);
        if (v[i]->title) kit::sectionHeader(v[i]->title);
        v[i]->draw();
        ImGui::EndChild();
    }
}

}  // namespace modepanel
