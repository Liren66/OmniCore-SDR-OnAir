// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A cheap look for the ATSC 3.0 bootstrap at the radio's rate: tells the places where the full search is worth its time. Every symbol of a
// bootstrap repeats 520 of its samples (at 6.144 Msamples/s) 2048 samples later, whatever the carrier offset is, and the phase between the two is
// the same in all of them: four symbols are added up, so a third of the samples and a threshold far under that of the full search are enough.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <vector>

namespace dect2 {
namespace atsc3 {

class BootstrapGate {
public:
    explicit BootstrapGate(double rate);
    // Looks at n samples, with the band around centreHz; what an earlier look at other samples found is forgotten.
    void look(const cf32* x, size_t n, double centreHz);
    // The same samples again with the band around another centre: a place counts when either look shows it.
    void lookAlso(const cf32* x, size_t n, double centreHz);
    // The first place at or after sample `from` where a bootstrap seems to begin (within about 50 samples, all four symbols inside the look), -1: none.
    long next(size_t from) const;

private:
    void measure(const cf32* x, size_t n, double centreHz);

    double rate_;
    int dec_ = 1, lag_ = 0;           // every dec_-th sample is kept; the repetition comes lag_ kept samples later
    int win_ = 0, off_[4] = {};       // in cells of kept samples: the length of the repeated part, and where it begins in each symbol
    int reach_ = 0;                   // cells from the start of the first symbol to that of the fifth
    std::vector<float> lowpass_, tapRe_, tapIm_;   // the filter, and the same moved to the centre with every value twice (for the two parts of a sample)
    std::vector<float> re_, im_;      // the kept samples
    std::vector<double> sum_;         // running sums over the cells: the product of a sample and its repetition (two parts), the energy of each
    std::vector<float> zr_, zi_;      // the normalised product of the window from each cell on
    std::vector<float> seen_;         // how much of a bootstrap begins at each cell, 0..1 squared
};

} // namespace atsc3
} // namespace dect2
