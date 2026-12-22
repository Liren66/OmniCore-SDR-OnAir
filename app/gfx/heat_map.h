// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
// The colours of every plt::PlotHeatmap (constellation density, Hunt, Sweep, the survey). Each view used to count on another one having added
// them: Hunt or Sweep opened first read past the end of the list of maps.
#include "plot.h"
#include "../ui/theme.h"

namespace plt {
struct HeatColours {
    HeatColours() { PushColormap(map()); }
    ~HeatColours() { PopColormap(); }
    HeatColours(const HeatColours&) = delete;
    HeatColours& operator=(const HeatColours&) = delete;
private:
    static int map() {   // black -> accent -> white, instead of the rainbow-like "hot" map
        static const int m = [] {
            const ImVec4 cols[4] = {ImVec4(0.02f, 0.03f, 0.05f, 1), ImVec4(0.10f, 0.28f, 0.45f, 1), pal::accent(), ImVec4(0.95f, 0.98f, 1.f, 1)};
            return AddColormap("onair", cols, 4);
        }();
        return m;
    }
};
} // namespace plt
