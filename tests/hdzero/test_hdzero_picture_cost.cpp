// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What decoding the HDZero picture blocks costs (feed and finish) at 720p60 and 1080p30, as a ratio to a chain of dependent products timed
// in the same program, and as a share of one core on this machine.
#include "dect2/hdzero/hdzero_picture.h"
#include "dect2/hdzero/hdzero_picture_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <vector>
using namespace dect2::hdzero;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

// seconds for one picture, the smallest of five runs. The cells are those of a small encoded picture, unit by unit, over and over.
static double picture(const PictureShape& s) {
    const PictureShape tile{20, 15, s.cellsPerUnit};
    const std::vector<uint8_t> t = encodePicture(tile, testPicture(tile.width(), tile.height(), 3));
    std::vector<uint8_t> cells(s.cells()), rel(s.cells(), 200);
    for (size_t i = 0; i < cells.size(); i++) cells[i] = t[i % t.size()];
    PictureDecoder d;
    d.configure(s);
    double best = 1e9;
    unsigned seen = 0;
    for (int run = 0; run < 5; run++) {
        const double t0 = threadCpuSecs();
        for (int n = 0; n < 40; n++) {
            for (size_t i = 0; i < cells.size(); i += 823) d.feed(i, std::min<size_t>(823, cells.size() - i), &cells[i], &rel[i]);
            seen += d.finish().y[(size_t)n];
        }
        best = std::min(best, (threadCpuSecs() - t0) / 40);
    }
    CHECK(seen > 0 && d.stats().units == s.units(), "decoded");
    return best;
}

int main() {
    const double chain = chainNs();
    const double a = picture({60, 90, 62}), b = picture({90, 135, 54});
    const double ua = a * 1e9 / (60 * 90) / chain, ub = b * 1e9 / (90 * 135) / chain;
    printf("  one product %.2f ns\n  720p60: %.2f ms a picture, %.1f %% of a core, %.0f products a unit\n  1080p30: %.2f ms a picture, %.1f %% of a core, %.0f products a unit\n",
           chain, a * 1e3, a * 60 * 100, ua, b * 1e3, b * 30 * 100, ub);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(ua < 600 * room && ub < 600 * room, "a unit costs %.0f and %.0f products", ua, ub);
    return testSummary("hdzero_picture_cost");
}
