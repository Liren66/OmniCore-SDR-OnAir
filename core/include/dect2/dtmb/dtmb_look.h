// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The cheap look in front of the frame search (dtmb_sync.h): does anything in a stretch of symbols repeat the way the header of a DTMB frame does?
#pragma once
#include <complex>
#include <vector>

namespace dect2::dtmb {

// The headers PN420 and PN945 are cyclic: their first and last symbols come again 255 or 511 symbols on, in every frame, whatever the phase of
// the PN sequence is. PN595 has no such repeat but is the same in every frame, 4375 symbols on. So the products x[n] conj(x[n + lag]) are summed
// over the frames, position by position, and over the length of the repeat: a header stands out at one place of the frame. Neither the offset of
// the carrier nor the echoes of the channel matter (they turn or scale all products alike), and the kind of body (C = 1 or 3780) does not either.
// The measure is the largest sum against what the sums over the frame usually are, so that nothing is learnt from one look to the next: a gap of zeros
// or an impulse is forgotten with its block. A steady carrier adds the same product everywhere; the mean over the frame takes it out.
class HeaderLook {
public:
    static constexpr int kLook = 33600;           // symbols of one look: seven frames of PN420 and PN945, six of PN595
    static constexpr float kThreshold = 20.f;     // on noise one look in twenty passes, and costs the search it would have saved
    // The largest measure of the three headers for kLook symbols
    float measure(const std::complex<float>* x);
    bool seen(const std::complex<float>* x) { return measure(x) >= kThreshold; }

private:
    std::vector<float> re_, im_, fr_, fi_, pow_;
    std::vector<double> cr_, ci_;
};

} // namespace dect2::dtmb
