// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The analyser's sweeps as linear power: every sweep goes into the newest / peak / average traces, and dB are made only when somebody asks
// for a report. An empty bin and the lowest level are kSaFloor, which reads -200 dB.
#pragma once
#include "dect2/specan/specan_dsp.h"
#include "specan_fft.h"
#include <vector>

namespace dect2 {

constexpr float kSaFloor = 1e-20f;

// 10 log10(p) for n powers of at least kSaFloor (error below 0.00003 dB; kSaFloor gives -200 exactly)
void saPowerDb(const float* p, float* db, size_t n);

// One radio step that is a whole sweep (a file, or a span inside one step): which transform bins make each grid bin, worked out once.
// The same bins and the same mean as SaStitcher::add.
struct SaStepMap {
    std::vector<uint32_t> grid;    // the grid bins this step covers
    std::vector<uint32_t> from;    // the transform bins of grid[r]: bin[from[r]] .. bin[from[r + 1] - 1]
    std::vector<uint32_t> bin;
    std::vector<float> scale;      // 1 / their number
    void build(const SaGrid& g, double loFreqHz, double rateHz, size_t n, double usableHz, const uint32_t* order);
    void apply(const float* pow, float* out) const;
};

// saRemoveSpurs on powers
int saRemoveSpursPower(float* p, size_t n, const SaGrid& g, const std::vector<double>& stepLos, double widthHz);

// SaTraces on powers
class SaPowerTraces {
public:
    int avgN = 8;
    void reset(size_t bins);
    float* next() { return next_.data(); }   // where the coming sweep is written (the bins not written keep what the sweep before last had)
    void update();                           // the sweep in next() is complete
    void resetPeak();
    size_t bins() const { return live_.size(); }
    const float* live() const { return live_.data(); }
    const float* peak() const { return peak_.data(); }
    const float* avg() const { return avg_.data(); }
private:
    SaFloats next_, live_, peak_, avg_;
    uint64_t sweeps_ = 0;
};

} // namespace dect2
