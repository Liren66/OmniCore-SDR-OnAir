// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The video pre-emphasis of FM television links (ITU-R F.405, the former CCIR 405), which satellite receivers and the amateur television gear of
// the 23 cm band and above use. The transmitter lowers the low video frequencies and raises the high ones, the receiver undoes it:
//   gain (dB) = 10 log10((1 + C f^2) / (1 + B f^2)) - A, f in MHz; 625 lines: A 11, B 0.4083, C 10.21; 525 lines: A 10, B 1.306, C 28.58
// One zero and one pole, so one first-order filter (bilinear transform); the two directions are each other's exact inverse at the same rate.
#pragma once
#include <cmath>
#include <utility>

namespace dect2 {

class AtvVideoEmphasis {
public:
    // lines: 625 or 525; transmit: the pre-emphasis, else the de-emphasis
    void configure(double fs, int lines, bool transmit) {
        const double A = lines == 525 ? 10.0 : 11.0, B = lines == 525 ? 1.306 : 0.4083, C = lines == 525 ? 28.58 : 10.21;
        const double g = std::pow(10.0, -A / 20), k = fs / (1e6 * std::acos(-1.0));      // k: 2 fs / (2 pi 1 MHz)
        const double z = k * std::sqrt(C), p = k * std::sqrt(B);                         // g (1 + z D) / (1 + p D), D = (1 - 1/z) / (1 + 1/z)
        double n0 = g * (1 + z), n1 = g * (1 - z), d0 = 1 + p, d1 = 1 - p;
        if (!transmit) { std::swap(n0, d0); std::swap(n1, d1); }
        b0_ = n0 / d0; b1_ = n1 / d0; a1_ = d1 / d0;
        reset();
    }
    void reset() { x1_ = y1_ = 0; }
    double step(double x) { const double y = b0_ * x + b1_ * x1_ - a1_ * y1_; x1_ = x; y1_ = y; return y; }
private:
    double b0_ = 1, b1_ = 0, a1_ = 0, x1_ = 0, y1_ = 0;
};

} // namespace dect2
