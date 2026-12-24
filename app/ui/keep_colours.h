// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Colours the user picked for something drawn over a picture (the map's grid) stay as picked under View > Light and High contrast: those
// themes turn the finished draw lists over (ui/light_theme.cpp), which made a black grid white and a white one black (#1008). The drawing
// code marks its vertices with a Scope; the theme leaves them alone. Interface thread only. Tested in tests/app/test_theme.cpp.
#pragma once
#include <algorithm>
#include <cstddef>
#include <vector>

namespace keepcol {

struct Range { const void* list; int from, to; };   // vertices [from, to) of a draw list
inline std::vector<Range> gRanges;
inline int gFrame = -1;

// frame: the interface's frame number. Marks of an earlier frame go (no theme on: nobody clears them).
inline void add(const void* list, int from, int to, int frame) {
    if (frame != gFrame) { gRanges.clear(); gFrame = frame; }
    if (to > from) gRanges.push_back({list, from, to});
}
inline void mark(const void* list, std::vector<unsigned char>& keep) {
    for (const Range& r : gRanges) {
        if (r.list != list) continue;
        const int n = (int)keep.size();
        for (int i = std::max(0, r.from); i < std::min(n, r.to); i++) keep[(size_t)i] = 1;
    }
}
inline void clear() { gRanges.clear(); }

// Everything added to dl while this lives keeps its colours. DrawList: ImDrawList (a template so that the test needs no ImGui)
template <class DrawList> class Scope {
public:
    Scope(DrawList* dl, int frame) : dl_(dl), from_(dl->VtxBuffer.Size), frame_(frame) {}
    ~Scope() { add(dl_, from_, dl_->VtxBuffer.Size, frame_); }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
private:
    DrawList* dl_;
    int from_, frame_;
};

}   // namespace keepcol
