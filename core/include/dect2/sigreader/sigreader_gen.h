// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals for the unknown signal reader: keyed, shifted and phase-keyed carriers with shaping, voice-like FM and AM, a steady carrier,
// noise, and a few whole signals to read (TestSignal). Made from the textbook definitions, nothing shared with the code that reads them.
#pragma once
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <memory>
#include <random>
#include <vector>

namespace dect2::sigreader::gen {
using cf = std::complex<float>;
constexpr double kPi = 3.14159265358979323846;

enum Kind { Fsk2, Gmsk, Fsk4, Ook, Bpsk, Qpsk, Psk8, KindCount };
inline const char* kindName(int k) { const char* n[] = {"2FSK", "GMSK", "4FSK", "OOK", "BPSK", "QPSK", "8PSK"}; return n[k]; }

// root raised cosine, t in symbols
inline double rrc(double t, double b) {
    if (std::fabs(t) < 1e-9) return 1 - b + 4 * b / kPi;
    if (std::fabs(std::fabs(t) - 1 / (4 * b)) < 1e-9) return b / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * b)) + (1 - 2 / kPi) * std::cos(kPi / (4 * b)));
    return (std::sin(kPi * t * (1 - b)) + 4 * b * t * std::cos(kPi * t * (1 + b))) / (kPi * t * (1 - 16 * b * b * t * t));
}
// a rectangle one symbol long through a Gaussian filter of bandwidth-time product bt, t in symbols from the middle
inline double gaussPulse(double t, double bt) {
    const double s = std::sqrt(std::log(2.0)) / (2 * kPi * bt);
    return 0.5 * (std::erf((t + 0.5) / (s * std::sqrt(2.0))) - std::erf((t - 0.5) / (s * std::sqrt(2.0))));
}

// sum of symbol[k] p(t - k), one value per sample; p is tabulated 512 to the symbol over +-span symbols
template <class P> inline std::vector<cf> shape(const std::vector<cf>& sym, size_t n, double sps, double offset, int span, P p) {
    constexpr int R = 512;
    std::vector<float> tab((size_t)(2 * span * R) + 2);
    for (size_t i = 0; i < tab.size(); i++) tab[i] = (float)p((double)i / R - span);
    std::vector<cf> y(n);
    for (size_t i = 0; i < n; i++) {
        const double t = (double)i / sps + offset;
        const long k0 = (long)std::ceil(t - span), k1 = (long)std::floor(t + span);
        float re = 0, im = 0;
        for (long k = std::max(0L, k0); k <= k1 && k < (long)sym.size(); k++) {
            const double u = (t - (double)k + span) * R;
            const size_t j = (size_t)u;
            const float a = (float)(u - (double)j), h = tab[j] + a * (tab[j + 1] - tab[j]);
            re += h * sym[(size_t)k].real(); im += h * sym[(size_t)k].imag();
        }
        y[i] = cf(re, im);
    }
    return y;
}

struct Mod {
    int kind = Bpsk;
    double rate = 4800;      // symbols per second
    double fs = 48000;
    double cfoHz = 0;        // carrier error
    double shiftHz = 0;      // FSK: between neighbouring levels
    double rolloff = 0.35;   // PSK
    double bt = 0.5;         // FSK and OOK: the Gaussian filter
};

// what was sent: symbol k (0 .. M - 1: the phase step, the frequency from low to high, off or on) has its middle at (k - offset) / rate
struct Sent { double offset = 0; std::vector<int> sym; };

// the clean signal, mean power 1, n samples; the carrier phase and the timing come from the seed. data: the symbols, over and over
inline std::vector<cf> modulate(const Mod& m, size_t n, std::mt19937& rng, Sent* sent = nullptr, const std::vector<int>* data = nullptr) {
    dect2::uniform_real_distribution<double> u(0, 1);
    const double sps = m.fs / m.rate, offset = u(rng), ph0 = 2 * kPi * u(rng);
    const size_t ns = (size_t)((double)n / sps) + 24;
    std::vector<cf> sym(ns);
    std::vector<cf> y;
    const int M = m.kind == Qpsk || m.kind == Fsk4 ? 4 : m.kind == Psk8 ? 8 : 2;
    std::vector<int> v(ns);
    for (size_t k = 0; k < ns; k++) v[k] = data ? (*data)[k % data->size()] : (int)(rng() % (unsigned)M);
    if (sent) *sent = {offset, v};
    if (m.kind == Bpsk || m.kind == Qpsk || m.kind == Psk8) {
        for (size_t k = 0; k < ns; k++) { const double a = 2 * kPi * v[k] / M + (M == 4 ? kPi / 4 : 0); sym[k] = cf((float)std::cos(a), (float)std::sin(a)); }
        const double b = m.rolloff;
        y = shape(sym, n, sps, offset, 6, [b](double t) { return rrc(t, b) * (0.54 + 0.46 * std::cos(kPi * t / 6)); });
    } else if (m.kind == Ook) {
        for (size_t k = 0; k < ns; k++) sym[k] = cf((float)v[k], 0);
        const double bt = m.bt;
        y = shape(sym, n, sps, offset, 3, [bt](double t) { return gaussPulse(t, bt); });
    } else {
        for (size_t k = 0; k < ns; k++) sym[k] = cf((float)(2 * v[k] - (M - 1)) * 0.5f, 0);
        const double bt = m.bt;
        const auto f = shape(sym, n, sps, offset, 3, [bt](double t) { return gaussPulse(t, bt); });
        y.resize(n);
        double ph = 0;
        for (size_t i = 0; i < n; i++) { ph += 2 * kPi * f[i].real() * m.shiftHz / m.fs; y[i] = cf((float)std::cos(ph), (float)std::sin(ph)); }
    }
    double p = 0;
    for (const cf& v : y) p += std::norm(v);
    const float g = (float)(1 / std::sqrt(p / (double)n));
    const double w = 2 * kPi * m.cfoHz / m.fs;
    cf rot((float)std::cos(ph0), (float)std::sin(ph0));
    const cf step((float)std::cos(w), (float)std::sin(w));
    for (size_t i = 0; i < n; i++) {
        const cf v = y[i] * g;
        y[i] = cf(v.real() * rot.real() - v.imag() * rot.imag(), v.real() * rot.imag() + v.imag() * rot.real());
        rot = cf(rot.real() * step.real() - rot.imag() * step.imag(), rot.real() * step.imag() + rot.imag() * step.real());
        if ((i & 511) == 511) rot /= std::abs(rot);
    }
    return y;
}

inline void addNoise(std::vector<cf>& x, double power, std::mt19937& rng) {
    dect2::normal_distribution<float> g(0.f, (float)std::sqrt(power / 2));
    for (cf& v : x) { const float a = g(rng), b = g(rng); v += cf(a, b); }   // two statements: compilers order arguments differently
}
// Es/N0 for a signal of mean power 1
inline double noisePower(const Mod& m, double esN0Db) { return m.fs / m.rate / std::pow(10.0, esN0Db / 10); }

// speech-like audio, about +-1: noise and a few gliding harmonics, in syllables with pauses
inline std::vector<float> voice(size_t n, double fs, std::mt19937& rng) {
    dect2::uniform_real_distribution<double> u(0, 1);
    dect2::normal_distribution<double> g(0, 1);
    std::vector<float> a(n);
    double lp = 0, hp = 0, env = 0, target = 0, f0 = 120, ph = 0, left = 0;
    const double klp = 1 - std::exp(-2 * kPi * 2500 / fs), khp = 1 - std::exp(-2 * kPi * 250 / fs), ke = 1 - std::exp(-1 / (0.02 * fs));
    for (size_t i = 0; i < n; i++) {
        if (left <= 0) { left = (0.08 + 0.2 * u(rng)) * fs; target = u(rng) < 0.25 ? 0.02 : 0.3 + 0.7 * u(rng); f0 = 90 + 180 * u(rng); }
        left -= 1;
        env += ke * (target - env);
        ph += 2 * kPi * f0 / fs;
        lp += klp * (g(rng) - lp);
        hp += khp * (lp - hp);
        a[i] = (float)(env * (0.9 * (lp - hp) + 0.3 * std::sin(ph) + 0.2 * std::sin(3 * ph) + 0.15 * std::sin(7 * ph)));
    }
    return a;
}
inline std::vector<cf> fmVoice(size_t n, double fs, double devHz, double cfoHz, std::mt19937& rng) {
    const auto a = voice(n, fs, rng);
    std::vector<cf> y(n);
    double ph = 0;
    for (size_t i = 0; i < n; i++) { ph += 2 * kPi * (cfoHz + devHz * std::max(-1.f, std::min(1.f, a[i]))) / fs; y[i] = cf((float)std::cos(ph), (float)std::sin(ph)); }
    return y;
}
inline std::vector<cf> amVoice(size_t n, double fs, double depth, double cfoHz, std::mt19937& rng) {
    const auto a = voice(n, fs, rng);
    std::vector<cf> y(n);
    double ph = 0;
    for (size_t i = 0; i < n; i++) {
        ph += 2 * kPi * cfoHz / fs;
        const double e = 1 + depth * std::max(-1.f, std::min(1.f, a[i]));
        y[i] = cf((float)(e * std::cos(ph)), (float)(e * std::sin(ph)));
    }
    return y;
}

// An endless signal to read, for the built-in test signal: a 50 baud teleprinter text (ITA2, ITU-T F.1), 1200 baud packets (HDLC,
// ISO/IEC 13239), a QPSK frame of 256 bits over and over, or 4800 baud 2-FSK in bursts of 50 ms every 120 ms.
class TestSignal {
public:
    enum Which { Teletype, Packet, Frames, Bursts, WhichCount };
    static const char* name(Which w);
    static const char* teletypeText();
    TestSignal(Which w, double fs, double offsetHz = 0, double snrDb = 15, uint32_t seed = 1);   // snrDb: Es/N0
    ~TestSignal();
    void generate(std::complex<float>* out, size_t n);
    double rate() const;       // symbols per second
    double widthHz() const;    // about what the signal occupies

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};
}   // namespace dect2::sigreader::gen
