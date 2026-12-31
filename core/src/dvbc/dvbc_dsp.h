// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-C receiver: the parts that run for every sample and every symbol (private header, used by dvbc_rx.cpp). Real and imaginary parts are in
// arrays of their own throughout.
#pragma once
#include "dect2/dvbc/dvbc.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace dvbcdsp {

// The decision grid of a constellation, everything looked up by grid cell
struct Grid {
    float k = 1, unit = 1;            // cells per unit of amplitude; half a cell
    int cells = 4, bits = 4;
    bool square = true;               // every cell has its own point: the point follows from the cell without a table
    float dr[256], di[256];           // the decided point ...
    float pr[256], pi[256];           // ... divided by its power, for the phase of a symbol against it
    uint8_t sym[256], symConj[256];   // its symbol value, and that of the point mirrored on the real axis (inverted spectrum)
    uint8_t quad[256], low[256];      // by symbol value: the quadrant of the two differentially coded bits, and the other bits
};
const Grid& grid(int qam);

// Takes the DC offset out (a one-pole average, 16 samples at a time) and shifts the frequency
struct Mixer {
    double dcR = 0, dcI = 0, ph = 0;   // ph: the oscillator's phase at the next sample
    void run(const cf32* x, float* yr, float* yi, size_t n, double step, double dcRate);
};

constexpr int kMaxTaps = 96;
constexpr int kPhases = 256;
enum class Adapt { Blind, Hold, Trial, Locked };

// Matched filter at the timing loop's instants, automatic gain, Gardner timing loop, equaliser and carrier loop
struct Loop {
    // timing: `tau` is the time half a symbol before the next one, in samples of the input buffer
    double tau = 0, sps = 1.44, tnu = 0;
    int K = 12, stride = 24;           // the filter reaches K samples to each side; taps per phase, a multiple of 8
    std::vector<float> taps;
    float prevR = 0, prevI = 0;        // the symbol before
    double agcP = 0, gain = 1;
    uint64_t agcN = 0;
    // equaliser: the last nTaps half symbols, stored twice so that a window is always in one piece
    int nTaps = 28, upos = 0, tick = 0;
    float ur[2 * kMaxTaps] = {}, ui[2 * kMaxTaps] = {};
    float wr[kMaxTaps] = {}, wi[kMaxTaps] = {};
    double theta = 0, nu = 0;          // carrier loop (radians, radians per symbol)

    void setFilter(double samplesPerSymbol, double rollOff);
    static size_t reserveBeyond() { return 8; }   // the input buffer is readable (and finite) this far past its end
};
// Runs until `maxSyms` symbols are out (in zr, zi) or the input is used up; returns the number of symbols, -1 when the numbers left the range of a float.
// mu: the step of the equaliser. Blind and Hold give the equaliser's output, Trial and Locked the output turned by the carrier loop.
int runLoop(Loop& s, Adapt how, const Grid* g, float mu, const float* xr, const float* xi, size_t n, int maxSyms, float* zr, float* zi);

// The phase of every symbol measured again from its neighbours' decisions, then the decisions
constexpr int kBlock = 1024, kMargin = 16, kSpan = kBlock + 2 * kMargin;
struct Smoother {
    float outR[kSpan], outI[kSpan];    // the symbols turned by the phase found
    int cell[kBlock];                  // the decisions of the block without its margins
    double err[kBlock / 16], sig[kBlock / 16];   // power of the errors and of the decided points, by 16 symbols
    void run(const float* zr, const float* zi, const Grid& g);
private:
    float dr_[kSpan], di_[kSpan], gr_[kSpan + 16], gi_[kSpan + 16];
};

// Symbols to bytes: the quadrant is coded as a difference
struct BytePacker {
    int m = 6, prevQuad = 0, have = 0;
    uint64_t acc = 0;                  // the last `have` bits (below 8 between calls)
    void push(const Grid& g, const int* cell, int n, bool conj, std::vector<uint8_t>& out);
};

// True for a Reed-Solomon (204, 188) word without errors
bool rsWordClean(const uint8_t* word204);

} // namespace dvbcdsp
} // namespace dect2
