// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The spectrum analyser's transform: samples in, power per bin out. The window, the split into real and imaginary parts and the first
// stage are one pass over the samples, the last two stages and the power are another, and nothing is put into frequency order: order()
// says where a bin stands. Four floats at a time, so a processor without AVX2 runs it at full speed.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {

// floats that start on a 64 byte line, a multiple of 16 of them
class SaFloats {
public:
    void assign(size_t n, float v) {
        v_.assign((n + 15) / 16 * 16 + 16, v);
        off_ = (size_t)((64 - ((uintptr_t)v_.data() & 63)) & 63) / 4;
        n_ = n;
    }
    float* data() { return v_.data() + off_; }
    const float* data() const { return v_.data() + off_; }
    size_t size() const { return n_; }
    size_t padded() const { return (n_ + 15) / 16 * 16; }   // the loops may run this far
    void swap(SaFloats& o) { v_.swap(o.v_); std::swap(off_, o.off_); std::swap(n_, o.n_); }
    SaFloats() = default;
    SaFloats(const SaFloats&) = delete;
    SaFloats& operator=(const SaFloats&) = delete;
private:
    std::vector<float> v_;
    size_t off_ = 0, n_ = 0;
};

class SaPowerFft {
public:
    // n: a power of two from 64. frames: how many transforms are added into one spectrum, whose bins are then the mean power (full scale = 1)
    SaPowerFft(int n, int frames);
    int size() const { return n_; }
    // One transform of n samples with a Hann window; its power goes to pow (n values), added to what is there unless first
    void add(const cf32* x, float* pow, bool first);
    // order()[i]: where bin i of the spectrum (bin 0 = lowest frequency) stands in pow
    const uint32_t* order() const { return order_.data(); }
    struct Stage { int len; size_t tw; };   // blocks of len samples, their factors from tw on (24 floats for each four samples of a quarter)
private:
    int n_;
    SaFloats win_, tw_, re_, im_;
    std::vector<Stage> stages_;             // from the longest to len 16
    std::vector<uint32_t> order_;
};

} // namespace dect2
