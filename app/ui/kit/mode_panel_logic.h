// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The pane widths of the layout helper (mode_panel.h). No ImGui here, so tests/app/test_mode_panel.cpp can check them.
#pragma once
#include <algorithm>
#include <vector>

namespace modepanel {

// Widths of the panes of the layout helper. weights: relative widths; minW: the narrowest a pane may be. When all panes do not fit side by
// side, `columns` says how many go on the first row (the rest wrap to the next rows); a single column stacks them all.
struct PaneLayout { int perRow = 1; std::vector<float> widths; };
inline PaneLayout layoutPanes(float avail, float gap, const std::vector<float>& weights, float minW) {
    PaneLayout r;
    const int n = (int)weights.size();
    if (n == 0) return r;
    int per = n;
    while (per > 1 && avail - gap * (per - 1) < minW * per) per--;
    r.perRow = per;
    for (int i = 0; i < n; i++) {
        const int first = (i / per) * per, last = std::min(n, first + per);
        float sum = 0;
        for (int j = first; j < last; j++) sum += std::max(0.01f, weights[j]);
        const float room = avail - gap * (float)(last - first - 1);
        r.widths.push_back(std::max(1.f, room * std::max(0.01f, weights[i]) / sum));
    }
    return r;
}

}  // namespace modepanel
