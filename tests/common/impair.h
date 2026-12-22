// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Real-world faults applied to a clean test signal, written independently of every receiver, so a test cannot pass only
// because the generator and the receiver share the same assumption. See REAL_WORLD_CHECKLIST.md.
#pragma once
#include <algorithm>
#include <cmath>
#include "dect2/common/stable_random.h"
#include "dect2/dsp/simd.h"
#include <complex>
#include <cstdint>
#include <random>
#include <vector>

namespace impair {
using cf32 = std::complex<float>;

// Turn the whole signal by hz (a tuning error, or a channel that is not centred).
inline void shift(std::vector<cf32>& x, double hz, double rate) {
    const double w = 2 * M_PI * hz / rate;
    // the turn of sample n = that of its block's first sample times a table: two sines per 256 samples instead of two per sample, in double
    // (the same values to about 1e-15)
    constexpr size_t B = 256;
    double tc[B], ts[B];
    for (size_t k = 0; k < B; k++) { tc[k] = std::cos(w * (double)k); ts[k] = std::sin(w * (double)k); }
    float* f = reinterpret_cast<float*>(x.data());
    for (size_t n = 0; n < x.size(); n += B) {
        const double c0 = std::cos(w * (double)n), s0 = std::sin(w * (double)n);
        const size_t m = std::min(B, x.size() - n);
        for (size_t k = 0; k < m; k++) {
            const float c = (float)(c0 * tc[k] - s0 * ts[k]), s = (float)(c0 * ts[k] + s0 * tc[k]);
            float* v = f + 2 * (n + k);
            const float re = v[0] * c - v[1] * s, im = v[0] * s + v[1] * c;
            v[0] = re; v[1] = im;
        }
    }
}

// The 32 taps (k = -15 .. 16) of a Hann-windowed sinc interpolator at f samples after the middle one, 0 <= f < 1: three sines per position,
// by the addition theorems
//   sin(pi (k - f)) = -(-1)^k sin(pi f),  cos(pi (k - f) / H) = cos(pi k / H) cos(pi f / H) + sin(pi k / H) sin(pi f / H)
// (64 sines per output sample before: most of the time of every long test with a clock error). The same values to 4e-16.
struct SincTaps {
    static constexpr int H = 16, T = 2 * H;
    double sgn[T], kd[T], ck[T], sk[T];
    SincTaps() {
        for (int j = 0; j < T; j++) {
            const int k = j - H + 1;
            sgn[j] = (k & 1) ? 1.0 / M_PI : -1.0 / M_PI;
            kd[j] = k;
            ck[j] = 0.5 * std::cos(M_PI * k / H);
            sk[j] = 0.5 * std::sin(M_PI * k / H);
        }
    }
    DECT2_SIMD_MEMBER_BODY void at(double f, double* h) const {
        const double sf = std::sin(M_PI * (f < 0.5 ? f : 1.0 - f));   // sin(pi f), exact near f = 1 too
        const double cw = std::cos(M_PI * f / H), sw = std::sin(M_PI * f / H);
        for (int j = 0; j < T; j++) h[j] = sgn[j] * sf / (kd[j] - f) * (0.5 + ck[j] * cw + sk[j] * sw);
        if (f < 1e-12) h[H - 1] = 1.0;          // on a sample: its own tap is 1
        if (1.0 - f < 1e-12) h[H] = 1.0;
    }
};

// The interpolation of clock(): output n is input position H + n * step (added up), as long as the taps lie inside; returns the number of outputs
DECT2_SIMD_BODY size_t clockRunBody(const SincTaps& taps, const float* x, size_t n, double step, float* out) {
    constexpr int H = SincTaps::H, T = SincTaps::T;
    size_t m = 0;
    for (double t = H; t < (double)n - H - 1; t += step) {
        const int64_t i = (int64_t)t;   // (t > 0)
        double h[T];
        taps.at(t - (double)i, h);
        const float* v = x + 2 * (i - H + 1);
        double a[4] = {};
        for (int j = 0; j < T; j += 2) {
            a[0] += h[j] * (double)v[2 * j];
            a[1] += h[j] * (double)v[2 * j + 1];
            a[2] += h[j + 1] * (double)v[2 * j + 2];
            a[3] += h[j + 1] * (double)v[2 * j + 3];
        }
        out[2 * m] = (float)(a[0] + a[2]); out[2 * m + 1] = (float)(a[1] + a[3]);
        m++;
    }
    return m;
}
#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET inline size_t clockRunAvx2(const SincTaps& taps, const float* x, size_t n, double step, float* out) { return clockRunBody(taps, x, n, step, out); }
#endif

// A sample clock that is ppm too fast (positive) or too slow: the receiver gets (1 + ppm/1e6) times as many samples per second
// of signal. Windowed-sinc interpolation, 32 taps, good to well below the noise of any test.
inline std::vector<cf32> clock(const std::vector<cf32>& x, double ppm) {
    const double step = 1.0 / (1.0 + ppm * 1e-6);   // input samples per output sample
    static const SincTaps taps;
    std::vector<cf32> y((size_t)((double)x.size() / step) + 2);
    const float* in = reinterpret_cast<const float*>(x.data());
    float* out = reinterpret_cast<float*>(y.data());
#if defined(DECT2_X86_DISPATCH)
    y.resize(dect2::cpuHasAvx2() ? clockRunAvx2(taps, in, x.size(), step, out) : clockRunBody(taps, in, x.size(), step, out));
#else
    y.resize(clockRunBody(taps, in, x.size(), step, out));
#endif
    return y;
}

// I and Q swapped (the spectrum mirrored), as some radios and file formats deliver it.
inline void swapIq(std::vector<cf32>& x) { for (auto& v : x) v = cf32(v.imag(), v.real()); }

// IQ imbalance: the Q branch gainDb stronger than I and phaseDeg off quadrature (a direct-conversion radio's mixer)
inline void iqImbalance(std::vector<cf32>& x, double gainDb, double phaseDeg) {
    const float g = (float)std::pow(10.0, gainDb / 20), sp = (float)std::sin(phaseDeg * M_PI / 180), cp = (float)std::cos(phaseDeg * M_PI / 180);
    for (auto& v : x) v = cf32(v.real(), g * (v.imag() * cp + v.real() * sp));
}

// A DC spike of the given level relative to the signal's RMS.
inline void dc(std::vector<cf32>& x, double relDb) {
    double p = 0;
    for (auto& v : x) p += std::norm(v);
    const float a = (float)std::sqrt(p / (double)std::max<size_t>(1, x.size()) * std::pow(10.0, relDb / 10));
    for (auto& v : x) v += cf32(a, 0);
}

// Scale to a peak level and clip at +-1 on each axis (an overdriven 8-bit radio), then quantise to 8 bits.
inline void clip8(std::vector<cf32>& x, double gain) {
    auto q = [](float v) { v = std::fmax(-1.f, std::fmin(1.f, v)); return std::round(v * 127.f) / 127.f; };
    for (auto& v : x) v = cf32(q(v.real() * (float)gain), q(v.imag() * (float)gain));
}

// An echo delayed by d samples, relDb relative to the direct path (relDb > 0: the echo is the stronger one), turned by phase.
inline void echo(std::vector<cf32>& x, int d, double relDb, double phase = 1.0) {
    const float g = (float)std::pow(10.0, relDb / 20);
    const cf32 r = std::polar(g, (float)phase);
    for (size_t n = x.size(); n-- > (size_t)d;) x[n] += r * x[n - (size_t)d];
}

// Samples of unit noise that noise() keeps per thread (8 bytes each). A test that runs one long signal at many noise levels may raise it.
inline size_t noiseKeep = 4u << 20;

// The unit noise of one seed, kept between calls: a threshold search adds the noise of the same seed at every level, and drawing it was
// most of the time of many of them. The numbers are the same as without.
class UnitNoise {
public:
    // x[n] += sigma * noise n of the seed
    void add(std::vector<cf32>& x, float sigma, uint32_t seed) {
        if (!valid_ || seed != seed_) { rng_.seed(seed); seed_ = seed; valid_ = true; kept_.clear(); }
        const size_t want = std::min(x.size(), noiseKeep);
        dect2::normal_distribution<float> g;   // values come in pairs, one pair a sample: nothing is left over between samples
        if (kept_.capacity() < want) kept_.reserve(want);
        while (kept_.size() < want) kept_.push_back(cf32{g(rng_), g(rng_)});
        const size_t m = std::min(x.size(), kept_.size());
        float* d = reinterpret_cast<float*>(x.data());
        const float* s = reinterpret_cast<const float*>(kept_.data());
        for (size_t n = 0; n < 2 * m; n++) d[n] += s[n] * sigma;
        if (m == x.size()) return;
        std::mt19937 rest = rng_;               // beyond what is kept: drawn again each time
        for (size_t n = m; n < x.size(); n++) { const cf32 v{g(rest), g(rest)}; x[n] += cf32(v.real() * sigma, v.imag() * sigma); }
    }
private:
    std::mt19937 rng_;
    std::vector<cf32> kept_;
    uint32_t seed_ = 0;
    bool valid_ = false;
};

// White noise for an SNR in dB over the whole sample band.
inline void noise(std::vector<cf32>& x, double snrDb, uint32_t seed = 1) {
    double p = 0;
    for (auto& v : x) p += std::norm(v);
    p /= (double)std::max<size_t>(1, x.size());
    thread_local UnitNoise unit;
    unit.add(x, (float)std::sqrt(p * std::pow(10.0, -snrDb / 10) / 2), seed);
}

// Lost samples: remove n samples starting at sample at (a USB drop).
inline void drop(std::vector<cf32>& x, size_t at, size_t n) {
    if (at >= x.size()) return;
    x.erase(x.begin() + (ptrdiff_t)at, x.begin() + (ptrdiff_t)std::min(x.size(), at + n));
}

// Start in the middle: throw away the first n samples.
inline void skip(std::vector<cf32>& x, size_t n) { x.erase(x.begin(), x.begin() + (ptrdiff_t)std::min(n, x.size())); }
} // namespace impair
