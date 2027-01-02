// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Max-log soft bits of the ATSC 3.0 constellations from tables. The distance to a point minus |z|^2 is a plane over the cell z, so the soft bit
// of a label bit is the lowest plane of the points with a 1 minus the lowest of those with a 0, and only the few points that can be the nearest
// of their set near z have to be looked at. Exact: the tables leave out no point that can be the nearest one.
#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {
namespace atsc3 {

struct DemapTable {
    int eta = 0;
    // up to 256 points (first quadrant and its mirror images): a grid over the folded cell; the outer cells of the grid are open to infinity
    int grid = 0;
    float scale = 0;                // grid cells per unit
    std::vector<uint32_t> start;    // grid*grid + 1: the layers of each cell
    std::vector<float> layers;      // a layer: for the 0 lanes c[W], a[W], b[W] of the plane c - x*a - y*b, then the same for the 1 lanes
    // 1024 and 4096 points: two real axes, each soft bit a straight line between neighbouring thresholds
    struct Axis {
        float lo = 0, scale = 0;
        std::vector<int> first;     // of a fine uniform grid: the region at the left edge of each step
        std::vector<float> bp;      // the thresholds
        std::vector<float> line;    // per region: slope[8], offset[8]
    } axis[2];                      // real, imaginary
};

// The table of one constellation (points indexed by label), made once per (eta, rate15) and kept.
std::shared_ptr<const DemapTable> demapTable(int eta, int rate15, const std::vector<cf32>& points);
// llr[perm[s * eta + k]] = soft bit k of cell s, times invNv (and times w[s] when w is given), limited to +-20.
void demapCells(const DemapTable& t, const cf32* cells, int nc, float invNv, const float* w, const int* perm, float* llr);

} // namespace atsc3
} // namespace dect2
