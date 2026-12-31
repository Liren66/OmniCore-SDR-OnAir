// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ALS162 (formerly TDF / France Inter, Allouis, 162 kHz): the time code is phase modulation of the carrier.
//
// Sources: en.wikipedia.org/wiki/ALS162_time_signal, www.eecis.udel.edu/~mills/ntp/tdf.html, alpem.dev/posts/als162_rx_part1/.
// Each second 0 - 58 has a phase element of 100 ms: +1 rad in 25 ms, -2 rad in 50 ms, +1 rad in 25 ms. The zero crossing of the middle
// ramp is the second. A 1 sends a second element right after the first (-50 .. 150 ms), a 0 does not. Second 59 has none. The 100 ms
// before each second is unmodulated. The rest of the second carries other data whose format those sources do not give: it is not decoded,
// only its presence is measured. The minute code is in time_proto.h.
//
// The receiver finds the carrier with an FFT (within +-900 Hz), follows its frequency once a second, and takes the phase reference of a
// second from the carrier averaged over the 1 s around it (too slow to follow the modulation). Each second is read by correlation with the
// element (the maximum likelihood choice between the two signals).
#pragma once
#include <complex>
#include <cstdint>
#include <vector>

namespace dect2 {

// the phase (rad) of one element at t seconds from the second it marks
inline double als162Element(double t) {
    if (t <= -0.05 || t >= 0.05) return 0;
    if (t < -0.025) return (t + 0.05) / 0.025;
    if (t < 0.025) return -t / 0.025;
    return (t - 0.05) / 0.025;
}

class Als162Phase {
public:
    struct Second { double phase = 0, depth = 0; float levelDb = -200; double cfoHz = 0; };
    void reset();
    // one sample at 8 kHz, carrier near 0 Hz; true when a 1 kHz sample was made
    bool feed(std::complex<double> z);
    // after every 1000 samples of 1 kHz: where the second mark sits (0 .. 1 s of signal time) and how much of the element is there (0 .. 1)
    Second second();
    // the symbol of the second at signal time S (timesig::Sym); snrDb and the rms phase (rad) of the other data are set
    uint8_t read(double S, float& snrDb, float& extraRad) const;
    double edgeMs(double S) const;      // where this one second's element sits, ms after S; NAN if there is none
    float audio() const;                // "Listen": an 800 Hz tone while the phase is away from the carrier
private:
    static constexpr int kRing = 4096, kAcq = 16384;
    void acquire();
    std::complex<double> carrier(int64_t i0, double* coherence) const;
    std::complex<double> rel(int64_t i, int64_t i0, const std::complex<double>& c, double norm) const;
    double metric(int64_t i0, double offsetMs, const std::complex<double>& c) const;
    std::complex<float> at(int64_t i) const { return ring_[(size_t)(i & (kRing - 1))]; }
    std::vector<std::complex<float>> ring_, acq_, prof_;
    size_t acqN_ = 0;
    int64_t n_ = 0;
    std::complex<double> sum_{0, 0}, nco_{1, 0}, step_{1, 0}, prev_{0, 0}, slow_{0, 0}, last_{0, 0};
    int sumN_ = 0, weak_ = 0, folded_ = 0, miss_ = 0;
    int64_t k_ = 0;
    double f_ = 0, df_ = 0;
    bool have_ = false;
};

}  // namespace dect2
