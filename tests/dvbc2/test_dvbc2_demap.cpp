// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DVB-C2 demapper against the definition: for every bit the distance to the nearest point with a 1 less that to the nearest with a 0, at
// the bit's place in the code word. All five constellations.
#include "dect2/dvbc2/dvbc2.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::dvbc2;

int main() {
    std::mt19937 rng(7);
    std::normal_distribution<float> nd;
    for (int mod = 1; mod <= 5; mod++) {
        Fec f; f.fecType = 1; f.mod = mod; f.cod = 4;
        const Dims d = dims(f);
        CHECK(d.ok, "%s has no 5/6", modName(mod));
        const int bits = 2 * (mod + 1), points = 1 << bits;
        std::vector<cf32> cells((size_t)d.cells);
        std::vector<float> n0(cells.size()), llr((size_t)d.nLdpc);
        for (size_t i = 0; i < cells.size(); i++) {   // some cells lie outside the constellation
            n0[i] = 0.5f / (float)points * (0.5f + 0.1f * (float)(i % 11));
            cells[i] = cellPoint(mod, rng() % (unsigned)points) + cf32(std::sqrt(n0[i]) * nd(rng), std::sqrt(n0[i]) * nd(rng));
            if (i % 50 == 0) cells[i] *= 1.7f;
        }
        demapToCodeword(f, cells.data(), n0.data(), llr.data());
        const std::vector<int>& map = bitMap(f);
        float worst = 0;
        for (size_t i = 0; i < cells.size(); i += 25) {
            float best[2][12];
            for (auto& b : best) std::fill(b, b + 12, 1e30f);
            for (int l = 0; l < points; l++) {
                const float e = std::norm(cells[i] - cellPoint(mod, (unsigned)l));
                for (int p = 0; p < bits; p++) { float& b = best[l >> (bits - 1 - p) & 1][p]; b = std::min(b, e); }
            }
            for (int p = 0; p < bits; p++) {
                const float want = (best[1][p] - best[0][p]) / (2 * n0[i]);
                worst = std::max(worst, std::fabs(want - llr[(size_t)map[i * (size_t)bits + (size_t)p]]) / (1 + std::fabs(want)));
            }
        }
        printf("  %s: largest difference %.4f\n", modName(mod), worst);
        CHECK(worst < 0.01f, "%s: an LLR is off by %.4f", modName(mod), worst);
    }
    return testSummary("dvbc2 demap");
}
