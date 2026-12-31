// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Vector loops of the ionospheric sounder receiver (iono_fast.cpp): what it does to every input sample and to every detector bin.
#pragma once
#include <complex>
#include <cstddef>
#include <vector>

namespace dect2::iono {

// The input samples of a detector frame: re, im = x * win, split; a sample that is not finite counts as zero. Returns the power sum of x.
double windowSplit(const std::complex<float>* x, const float* win, size_t n, float* re, float* im);

// The power spectrum of a detector frame, 256 to 65536 points (a power of two), zero frequency in the middle. The transform is two rounds of
// short ones (up to 256 points, four side by side) that stay in the first level cache and need no reordering pass.
constexpr int kPeakBlock = 32;
class PowerSpectrum {
public:
    explicit PowerSpectrum(int n);
    // pw: n bins; blockMax[b]: the largest of the kPeakBlock bins of block b
    void run(const float* re, const float* im, float* pw, float* blockMax);
    struct Plan {
        int n1 = 0, n2 = 0;                  // n = n1 n2
        std::vector<float> tw1, tw2;         // of the short transforms
        std::vector<float> twHi, twLo;       // exp(-j 2 pi b k / n) for four b at a time, k = 16 hi + lo, as the product of two entries
        std::vector<float> mid, maxima;
    };
private:
    Plan p_;
};

// Dechirp in single precision: acc += sum x[k] z_k with z <- z w, w <- w dw, like dechirpScalar (iono_dechirp.h). The phasors restart from
// double precision every kChirpRun samples, so the sum is right to about 1e-6 and the phase does not drift over a sweep.
constexpr int kChirpRun = 256;
struct ChirpSteps {
    explicit ChirpSteps(std::complex<double> dw = 1.0);
    std::complex<double> dw, dwRun, zRun;    // over a run: w <- w dwRun, z <- z w^kChirpRun zRun
    std::complex<double> dw16, dwRun2;       // and of w^16 and w^kChirpRun
    float qr[16], qi[16], sr[16], si[16];    // lane k: its start over z w^k and its step over w^16
    float dr, di;                            // the change of every lane's step
};
void dechirpFast(const std::complex<float>* x, size_t n, std::complex<double>& z, std::complex<double>& w, const ChirpSteps& c, std::complex<double>& acc);

} // namespace dect2::iono
