// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The overlap check of the --shot runs (text_overlap.cpp): which pieces of text are drawn over each other. A run is one line of text as it
// was drawn, its ink rectangle already cut to what its clipping lets show. No ImGui here: tests/app/test_overlap_logic.cpp.
#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace overlap {

struct Run {
    int group = 0;                    // runs are compared within one group (a top-level window with its child windows)
    float x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    std::string text;
};
struct Hit { int a = 0, b = 0; float x = 0, y = 0, w = 0, h = 0; };

// two runs meet when their rectangles share at least 2 px across and 30 % of the lower one's height (a descender touching the next line's
// cap does not count). The same text at (nearly) the same place is a shadow or a bold copy, not an overlap.
inline bool meets(const Run& p, const Run& q, Hit* out = nullptr) {
    if (p.group != q.group) return false;
    const float x0 = std::max(p.x0, q.x0), x1 = std::min(p.x1, q.x1), y0 = std::max(p.y0, q.y0), y1 = std::min(p.y1, q.y1);
    const float w = x1 - x0, h = y1 - y0, lower = std::min(p.y1 - p.y0, q.y1 - q.y0);
    if (w < 2.f || h < std::max(2.f, 0.3f * lower)) return false;
    if (p.text == q.text && std::fabs(p.x0 - q.x0) <= 2.f && std::fabs(p.y0 - q.y0) <= 2.f) return false;
    if (out) { out->x = x0; out->y = y0; out->w = w; out->h = h; }
    return true;
}

inline std::vector<Hit> find(const std::vector<Run>& runs, size_t maxHits = 200) {
    std::vector<int> order(runs.size());
    for (size_t i = 0; i < runs.size(); i++) order[i] = (int)i;
    std::sort(order.begin(), order.end(), [&](int a, int b) { return runs[(size_t)a].group != runs[(size_t)b].group ? runs[(size_t)a].group < runs[(size_t)b].group : runs[(size_t)a].y0 < runs[(size_t)b].y0; });
    std::vector<Hit> hits;
    for (size_t i = 0; i < order.size() && hits.size() < maxHits; i++) {
        const Run& p = runs[(size_t)order[i]];
        for (size_t k = i + 1; k < order.size(); k++) {
            const Run& q = runs[(size_t)order[k]];
            if (q.group != p.group || q.y0 >= p.y1) break;   // sorted by top: nothing further down reaches this run
            Hit h;
            if (meets(p, q, &h)) { h.a = order[i]; h.b = order[k]; hits.push_back(h); if (hits.size() >= maxHits) break; }
        }
    }
    return hits;
}

}   // namespace overlap
