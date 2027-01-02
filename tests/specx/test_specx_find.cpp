// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The finder of the signal identifier (sigid::findRegions): a weak narrow signal in a wide span, a short burst, a weak wide signal in one piece,
// two alike beside each other kept apart, a narrow one beside a much stronger one, and noise, in which nothing is found. Everything is made here from filtered noise.
#include "dect2/engine/sig_ident.h"
#include "dect2/common/stable_random.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::sigid;
#include "../common/test_util.h"

namespace {

using Samples = std::vector<cf32>;

struct Gauss {
    std::mt19937 g; dect2::normal_distribution<float> d{0.f, 1.f};
    explicit Gauss(uint32_t s) : g(s) {}
    cf32 operator()() { const float a = d(g), b = d(g); return cf32(a, b) * (float)std::sqrt(0.5); }
};

Samples noise(size_t n, uint32_t seed) { Gauss g(seed); Samples x(n); for (cf32& v : x) v = g(); return x; }   // power 1

// Flat noise-like signal: snrDb over noise of power 1 inside its width, in the samples [from, to)
void addBand(Samples& x, double fs, double centre, double width, double snrDb, size_t from, size_t to, uint32_t seed, double over = 4) {
    Gauss g(seed);
    const double r = width / fs, amp = std::sqrt(std::pow(10.0, snrDb / 10));
    const int step = std::max(1, (int)(1 / (over * r))), half = (int)std::ceil(48 / (r * step));      // made at a lower rate, then a line between two samples
    std::vector<float> h((size_t)(2 * half + 1));
    double e = 0;
    for (int i = -half; i <= half; i++) {
        const double u = r * step * i, w = 0.5 + 0.5 * std::cos(3.14159265358979 * i / (half + 1));
        h[(size_t)(i + half)] = (float)(w * (i ? std::sin(3.14159265358979 * u) / (3.14159265358979 * u) : 1.0)); e += h[(size_t)(i + half)] * h[(size_t)(i + half)];
    }
    const size_t m = (to - from) / (size_t)step + 2;
    Samples in(m + h.size()), y(m);
    for (cf32& v : in) v = g();
    for (size_t k = 0; k < m; k++) { cf32 a = 0; for (size_t j = 0; j < h.size(); j++) a += in[k + j] * h[j]; y[k] = a * (float)(amp * std::sqrt(r / e)); }
    for (size_t i = from; i < to; i++) {
        const size_t k = (i - from) / (size_t)step;
        const float t = (float)((i - from) % (size_t)step) / step;
        x[i] += (y[k] * (1 - t) + y[k + 1] * t) * std::polar(1.f, (float)std::fmod(2 * 3.14159265358979 * centre / fs * (double)i, 2 * 3.14159265358979));
    }
}

std::vector<Region> on(const std::vector<Region>& r, double lo, double hi) {
    std::vector<Region> o;
    for (const Region& g : r) if (g.hiHz > lo && g.loHz < hi) o.push_back(g);
    return o;
}

} // namespace

int main() {
    const double fs = 1e6;
    const size_t n = 2000000;
    {   // 200 Hz wide, 10 dB: spread over the 500 Hz bins of a channel-wide search it is 2 dB weaker still, and one bin wide
        Samples x = noise(n, 1);
        addBand(x, fs, 123e3, 200, 7, 0, n, 2);
        const std::vector<Region> r = findRegions(x.data(), n, fs);
        CHECK(r.size() == 1, "narrow weak signal: %zu regions, expected 1", r.size());
        if (!r.empty()) CHECK(std::fabs(r[0].centreHz - 123e3) < 100 && r[0].hiHz - r[0].loHz < 1000, "narrow weak signal: %.0f Hz, %.0f wide", r[0].centreHz, r[0].hiHz - r[0].loHz);
    }
    {   // 50 kHz wide, on for 10 ms of two seconds
        Samples x = noise(n, 3);
        addBand(x, fs, -210e3, 50e3, 12, 700000, 710000, 4);
        const std::vector<Region> r = findRegions(x.data(), n, fs);
        CHECK(r.size() == 1, "short burst: %zu regions, expected 1", r.size());
        if (!r.empty()) {
            CHECK(std::fabs(r[0].centreHz + 210e3) < 8e3 && r[0].hiHz - r[0].loHz > 30e3 && r[0].hiHz - r[0].loHz < 80e3, "short burst: %.0f Hz, %.0f wide", r[0].centreHz, r[0].hiHz - r[0].loHz);
            CHECK(r[0].snrDb > 8 && r[0].snrDb < 16, "short burst: %.1f dB while on, expected about 12", r[0].snrDb);
        }
    }
    {   // 300 kHz wide at 5 dB, with a notch of 3 kHz in the middle
        Samples x = noise(n, 5);
        addBand(x, fs, 100e3 - 76.5e3, 150e3, 5, 0, n, 6);
        addBand(x, fs, 100e3 + 76.5e3, 150e3, 5, 0, n, 7);
        const std::vector<Region> r = findRegions(x.data(), n, fs), s = on(r, -50e3, 250e3);
        CHECK(r.size() == 1 && s.size() == 1, "wide flat signal: %zu regions, expected 1", r.size());
        if (!s.empty()) CHECK(s[0].loHz < -35e3 && s[0].hiHz > 235e3 && s[0].hiHz - s[0].loHz < 340e3, "wide flat signal: %.0f to %.0f", s[0].loHz, s[0].hiHz);
    }
    for (double snr : {6.0, 20.0}) {   // two channels of 100 kHz with 12 kHz between them, weak and strong
        Samples x = noise(n, 8);
        addBand(x, fs, -56e3, 100e3, snr, 0, n, 9);
        addBand(x, fs, 56e3, 100e3, snr, 0, n, 10);
        const std::vector<Region> r = findRegions(x.data(), n, fs);
        CHECK(r.size() == 2, "two neighbours at %.0f dB: %zu regions, expected 2", snr, r.size());
        for (const Region& g : r) CHECK(std::fabs(std::fabs(g.centreHz) - 56e3) < 6e3, "two neighbours at %.0f dB: one at %.0f Hz", snr, g.centreHz);
    }
    {   // two tones 40 kHz apart, 500 changes a second, nothing between them: one is up while the other is down
        Samples x = noise(n, 20);
        std::mt19937 bits(21);
        double ph = 0;
        bool up = false;
        for (size_t i = 0; i < n; i++) {
            if (i % 2000 == 0) up = bits() & 1;
            ph = std::fmod(ph + 2 * 3.14159265358979 * (up ? 170e3 : 130e3) / fs, 2 * 3.14159265358979);
            x[i] += std::polar(0.5f, (float)ph);
        }
        const std::vector<Region> r = findRegions(x.data(), n, fs);
        CHECK(r.size() == 1, "two tones of one signal: %zu regions, expected 1", r.size());
        if (!r.empty()) CHECK(r[0].loHz < 130.5e3 && r[0].hiHz > 169.5e3 && r[0].hiHz - r[0].loHz < 60e3, "two tones of one signal: %.0f to %.0f", r[0].loHz, r[0].hiHz);
    }
    {   // the same distance, but two senders: each with its own times and its own level
        Samples x = noise(n, 22);
        for (size_t k = 0; k < 8; k++) addBand(x, fs, 130e3, 12e3, 20, 40000 + k * 230000, 140000 + k * 230000, 23 + (uint32_t)k);
        for (size_t k = 0; k < 5; k++) addBand(x, fs, 170e3, 12e3, 12, 90000 + k * 370000, 290000 + k * 370000, 33 + (uint32_t)k);
        const std::vector<Region> r = findRegions(x.data(), n, fs);
        CHECK(r.size() == 2, "two senders side by side: %zu regions, expected 2", r.size());
    }
    // a narrow signal closer to a neighbour 20 to 40 dB stronger than the channel-wide search can part (244 Hz bins, a lobe of 8 of them)
    struct Near { double at, width, strongWidth, stronger; };
    for (const Near& c : {Near{1350, 60, 600, 20}, {-1700, 200, 900, 27}, {2150, 400, 500, 33}, {-2900, 700, 1300, 40}, {1900, 120, 250, 40}}) {
        Samples x = noise(n, 40);
        addBand(x, fs, 87e3, c.strongWidth, 15 + c.stronger, 0, n, 41, 25);
        addBand(x, fs, 87e3 + c.at, c.width, 15, 0, n, 42, 25);
        const std::vector<Region> r = findRegions(x.data(), n, fs), s = on(r, 87e3 + c.at - c.width / 2, 87e3 + c.at + c.width / 2);
        CHECK(r.size() == 2 && s.size() == 1, "%.0f Hz wide, %.0f Hz from one %.0f dB stronger: %zu regions, %zu on it", c.width, c.at, c.stronger, r.size(), s.size());
        if (s.size() == 1) CHECK(std::fabs(s[0].centreHz - 87e3 - c.at) < 100 && s[0].bwHz < c.width + 200, "%.0f Hz wide, %.0f Hz from one %.0f dB stronger: found at %.0f, %.0f wide", c.width, c.at, c.stronger, s[0].centreHz - 87e3, s[0].bwHz);
    }
    {   // and high up in a wide span, where the numbers of the fine spectrum's lines are large
        const double wide = 5e6;
        const size_t m = (size_t)std::min(wide * captureSeconds(wide), 4.19e6);
        Samples x = noise(m, 45);
        addBand(x, wide, 2e6, 300, 38, 0, m, 46);
        addBand(x, wide, 2e6 + 1800, 400, 20, 0, m, 47);
        const std::vector<Region> r = findRegions(x.data(), m, wide);
        CHECK(on(r, 2e6 - 200, 2e6 + 200).size() == 1, "two narrow signals 2 MHz up in 5 MHz: %zu regions", r.size());
        CHECK(findRegions(x.data(), m, INFINITY).empty() && findRegions(x.data(), m, NAN).empty(), "a sample rate that is no number");
    }
    {   // but the weak sidebands of a tone-modulated carrier stay with it
        Samples x = noise(n, 43);
        for (size_t i = 0; i < n; i++) x[i] += std::polar((float)(0.5 * (1 + 0.06 * std::cos(2 * 3.14159265358979 * 1700 / fs * (double)i))), (float)std::fmod(2 * 3.14159265358979 * 0.087 * (double)i, 2 * 3.14159265358979));
        const std::vector<Region> r = findRegions(x.data(), n, fs);
        CHECK(r.size() == 1, "carrier with two sidebands: %zu regions, expected 1", r.size());
    }
    // a very clean signal, whose skirts fill the whole span: its width is its own, at any rate
    for (const double rate : {240e3, 1e6, 2.4e6}) {
        const size_t n = 1 << 20;
        Samples x(n);
        for (int k = -50; k <= 50; k++) {                          // 10 kHz of carriers 100 Hz apart, noise 120 dB below, skirts of a step at both ends
            const double w = 2 * 3.14159265358979 * (k * 100.0 + 0.3 * rate / 4) / rate;
            std::complex<double> z = std::polar(0.1, 0.7 * k * k), t = std::polar(1.0, w);
            for (size_t i = 0; i < n; i++) { x[i] += std::complex<float>(z); z *= t; }
        }
        for (size_t i = 0; i < n; i++) { const float d = 1e-5f / (1 + (float)std::min(i % 65536, 65536 - i % 65536)); x[i] += std::complex<float>(d * 300, 0); }
        const std::vector<Region> r = findRegions(x.data(), n, rate);
        if (!r.empty()) std::printf("clean 10 kHz at %.2f Msps: region %.0f kHz, width %.1f kHz\n", rate / 1e6, (r[0].hiHz - r[0].loHz) / 1e3, r[0].bwHz / 1e3);
        CHECK(!r.empty() && r[0].bwHz > 9e3 && r[0].bwHz < 13e3 && std::fabs(r[0].centreHz - 0.075 * rate) < 1e3, "clean 10 kHz at %.2f Msps: %.1f kHz", rate / 1e6, r.empty() ? 0.0 : r[0].bwHz / 1e3);
    }
    for (uint32_t s = 0; s < 12; s++) {
        const double rate = s % 3 == 0 ? 48e3 : s % 3 == 1 ? 1e6 : 5e6;
        const Samples x = noise((size_t)std::min(rate * captureSeconds(rate), 1.5e6), 100 + s);
        const std::vector<Region> r = findRegions(x.data(), x.size(), rate);
        CHECK(r.empty(), "noise at %.0f samples/s: %zu regions", rate, r.size());
    }
    return testSummary("specx_find");
}
