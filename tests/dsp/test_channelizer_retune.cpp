// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel filter follows a carrier that drifts, or a dial that moved: after setShift the carrier is at zero again, without a jump of the phase.
#include "dect2/dsp/carrierfind.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>
using namespace dect2;

static constexpr double kPi = 3.14159265358979323846, kIn = 2.4e6, kOut = 48e3;

// the mean frequency of y[from, to) in Hz, and the largest step of the phase from one sample to the next (rad)
static double meanHz(const std::vector<cf32>& y, size_t from, size_t to, double& most) {
    std::complex<double> s = 0;
    most = 0;
    for (size_t i = from + 1; i < to; i++) {
        const std::complex<double> z = std::complex<double>(y[i]) * std::conj(std::complex<double>(y[i - 1]));
        s += z;
        most = std::max(most, std::fabs(std::arg(z)));
    }
    return std::arg(s) * kOut / (2 * kPi);
}

int main() {
    const struct { double from, to; } cases[] = {{100e3, 103e3}, {-400e3, -399e3}, {0, 5e3}, {5e3, 0}, {250e3, -250e3}};
    for (const auto& c : cases) {
        Channelizer ch;
        CHECK(ch.configure(kIn, kOut, c.from, 16e3), "configure");
        // a carrier at c.from that moves to c.to with its phase going on; the filter is told at the same sample, in the middle of a block of the mixer's table
        const size_t half = 240123, n = 2 * half;
        std::vector<cf32> x(n), y;
        double ph = 0.4;
        for (size_t i = 0; i < n; i++) { x[i] = std::polar(0.5f, (float)ph); ph = std::remainder(ph + 2 * kPi * (i < half ? c.from : c.to) / kIn, 2 * kPi); }
        ch.process(x.data(), half, y);
        const size_t mid = y.size();
        ch.setShift(c.to);
        CHECK(ch.shiftHz() == c.to, "shift %.0f", ch.shiftHz());
        ch.process(x.data() + half, n - half, y);
        double jump = 0, unused = 0;
        const double before = meanHz(y, mid / 2, mid, unused), after = meanHz(y, mid + 400, y.size(), unused);
        meanHz(y, mid / 2, y.size(), jump);
        CHECK(std::fabs(before) < 1 && std::fabs(after) < 1, "%.0f to %.0f Hz: %.1f Hz before, %.1f Hz after", c.from, c.to, before, after);
        CHECK(jump < 0.05, "%.0f to %.0f Hz: the phase jumps by %.2f rad", c.from, c.to, jump);
    }
    return testSummary("channelizer retune");
}
