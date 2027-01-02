// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the demodulator: from the samples and what the measuring part found (sigreader_measure.h) to symbols and bits, burst
// by burst. It works on the whole capture at once: the clock and the carrier are fitted to all of a burst, not chased along it.
// What the signal cannot tell (which level or phase means which bit, whether bits are phase changes) comes out as a list of candidate bit
// streams for sigreader_bits.h to try. Inverted copies are left out: the bit layer reads both polarities.
#pragma once
#include "dect2/sigreader/sigreader_bits.h"
#include "dect2/sigreader/sigreader_measure.h"
#include <string>
#include <vector>

namespace dect2::sigreader {

struct Stream {
    std::string name;             // "direct", "Gray", "differential Gray" ...
    Bits bits;                    // first bit of a symbol first
    std::vector<float> soft;      // one a bit: above 0 for a 1; about 1 in size for a symbol right on its point
};

struct Burst {
    std::vector<double> time;     // one a symbol: its middle, in seconds from the first sample
    std::vector<cf32> symbols;    // PSK: the point, turned upright, radius about 1; FSK: the level, -1 and 1 (or -3 .. 3); OOK: 0 to 1
    std::vector<Stream> streams;  // the plain reading first
    double evm = 1;               // rms distance from the ideal points, over their rms size
    double symbolRate = 0;        // as fitted over this burst
    double carrierHz = 0;         // from the samples' centre
};

struct Demodulated { std::vector<Burst> bursts; };   // empty for Family::Unknown

// x, n, rateHz: the samples given to measureSignal; m: its answer
Demodulated demodulate(const cf32* x, size_t n, double rateHz, const Measurement& m);

// the candidate bit streams of b.symbols (and b.evm), again after the symbols were changed
void sliceSymbols(Family f, Burst& b);

}  // namespace dect2::sigreader
