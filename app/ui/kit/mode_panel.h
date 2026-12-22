// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Panes side by side when they fit, stacked when they do not (the lightning position view). A pane is a titled, scrolling child.
#pragma once
#include <functional>
#include <initializer_list>

namespace modepanel {

struct Pane {
    const char* id;                        // unique in the view
    const char* title;                     // already translated; null: no title line
    std::function<void()> draw;
    float weight = 1.f;                    // relative width in a row
    float minHeight = 180.f;               // when stacked (in unscaled pixels)
};
void panes(std::initializer_list<Pane> list, float minPaneWidth = 330.f);

}  // namespace modepanel
