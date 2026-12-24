// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, any raster: the streaming decimating low-pass the picture (atv_nbtv.cpp) and its sound carrier (atv_nbtv_sound_rx.cpp) use.
#pragma once
#include "atv_dsp.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cstring>
#include <vector>

namespace dect2::atvdsp {

// a streaming decimating FIR on I and Q
struct CDec {
    std::vector<float> h, hi, hq, xi, xq;
    int d = 1, cnt = 0;
    void design(std::vector<float> t, int dd) { h = std::move(t); d = std::max(1, dd); hi.assign(h.size() - 1, 0.f); hq = hi; cnt = 0; }
    void reset() { std::fill(hi.begin(), hi.end(), 0.f); std::fill(hq.begin(), hq.end(), 0.f); cnt = 0; }
    size_t run(const float* ii, const float* qq, size_t n, std::vector<float>& oi, std::vector<float>& oq) {
        const size_t nt = h.size(), base = nt - 1;
        xi.resize(base + n); xq.resize(base + n);
        memcpy(xi.data(), hi.data(), base * sizeof(float)); memcpy(xi.data() + base, ii, n * sizeof(float));
        memcpy(xq.data(), hq.data(), base * sizeof(float)); memcpy(xq.data() + base, qq, n * sizeof(float));
        size_t o = 0;
        const size_t j0 = (size_t)(d - 1 - cnt);
        oi.resize(n / (size_t)d + 2); oq.resize(oi.size());
        if (j0 < n) {
            o = (n - 1 - j0) / (size_t)d + 1;
            desamp(xi.data() + j0, d, h.data(), oi.data(), (int)o, (int)nt);
            desamp(xq.data() + j0, d, h.data(), oq.data(), (int)o, (int)nt);
        }
        cnt = (int)(((size_t)cnt + n) % (size_t)d);
        memcpy(hi.data(), xi.data() + n, base * sizeof(float)); memcpy(hq.data(), xq.data() + n, base * sizeof(float));
        return o;
    }
};

} // namespace dect2::atvdsp
