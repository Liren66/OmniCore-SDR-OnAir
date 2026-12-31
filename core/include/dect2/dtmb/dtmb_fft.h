// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mixed-radix complex FFT for lengths whose prime factors are 2, 3, 5 and 7 (DTMB: 3780 = 2^2 3^3 5 7). Stockham self-sorting passes on split
// (planar) arrays, so that the inner loops run over contiguous floats and vectorise.
#pragma once
#include "dect2/common/ring.h"
#include <vector>

namespace dect2::dtmb {

class MixedFft {
public:
    explicit MixedFft(int n);               // throws std::invalid_argument for other lengths
    int size() const { return n_; }
    // In place, unnormalised: forward uses exp(-j...), inverse exp(+j...) (the plain sum, like Fft in fftutil.h)
    void forward(cf32* x) { run(x, false); }
    // the same for an x that is zero but for its first `head` and last `tail` values; what lies between them is not read (any values may stand there)
    void forwardEnds(cf32* x, int head, int tail);
    void inverse(cf32* x) { run(x, true); }

private:
    struct Level { int r, n, m, s; std::vector<float> twr, twi; };   // twiddles exp(-j 2 pi p k / n) at [(k - 1) * m + p]
    void run(cf32* x, bool inv, size_t from = 0);
    template <class W>                      // the widest vector
    void runBody(cf32* x, bool inv, size_t from);        // compiled twice on x86-64: baseline and AVX2 (see dect2/dsp/simd.h)
    void runAvx2(cf32* x, bool inv, size_t from);
    int n_;
    std::vector<Level> levels_;             // in the order of computation; `from`: the levels before it are done, their result in ar_, ai_
    std::vector<float> ar_, ai_, br_, bi_;
};

} // namespace dect2::dtmb
