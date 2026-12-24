// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Marine VHF squelch on a softly modulated coast station (#614: Lyngby Radio, channel 5, 160.850 MHz): short words with pauses of 0.45 s between
// them on a carrier about 17 dB over the noise of its channel. The squelch must stay open from the first word to the end of the transmission (it
// used to close in every pause, about half of the audio was missing), close after the carrier went, and a carrier that never carries speech must
// not open it.
#include "dect2/marinevhf/marinevhf_rx.h"
#include "dect2/marinevhf/marinevhf_tel.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static const double kFs = 6.0e6, kCenter = 158.55e6;

int main() {
    const double dur = 7.0, t0 = 0.6, t1 = 5.0, wordSec = 0.25, stepSec = 0.70;   // a call is closed 1 s after its signal went
    const size_t n = (size_t)(dur * kFs);
    std::vector<cf32> x(n);
    std::mt19937 rng(614);
    std::normal_distribution<float> g(0.f, 0.01f);
    double phi = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = (double)i / kFs;
        x[i] = cf32(g(rng), g(rng));
        if (t >= t0 && t < t1) {   // the coast station: 700 Hz of deviation in the words, none between them
            const double u = std::fmod(t - t0, stepSec);
            const double m = u < wordSec ? 0.6 * std::sin(2 * M_PI * 800 * t) + 0.4 * std::sin(2 * M_PI * 1300 * t) : 0.0;
            phi += 2 * M_PI * 700.0 * m / kFs;
            const double ph = 2 * M_PI * (160.850e6 - kCenter) * t + phi;
            x[i] += cf32((float)(0.004 * std::cos(ph)), (float)(0.004 * std::sin(ph)));
        }
        const double ph2 = 2 * M_PI * (156.800e6 - kCenter) * t;   // channel 16: a carrier with nothing on it, all the time
        x[i] += cf32((float)(0.004 * std::cos(ph2)), (float)(0.004 * std::sin(ph2)));
        const double ph3 = 2 * M_PI * (156.300e6 - kCenter) * t;   // channel 6: a weaker one, 12 dB over the noise, where the discriminator clicks
        x[i] += cf32((float)(0.0029 * std::cos(ph3)), (float)(0.0029 * std::sin(ph3)));
    }
    std::mutex mu;   // before the receiver: its last blocks arrive while it is destroyed
    std::vector<float> a5;
    size_t open16 = 0, open6 = 0;
    MarineVhfReceiver rx;
    rx.setSilent(true);
    rx.setChannelTap([&](int number, char suffix, const float* p, size_t k) {
        std::lock_guard<std::mutex> lk(mu);
        if (number == 5 && !suffix) a5.insert(a5.end(), p, p + k);
        if (number == 16 && !suffix) for (size_t i = 0; i < k; i++) open16 += p[i] != 0.f;
        if (number == 6 && !suffix) for (size_t i = 0; i < k; i++) open6 += p[i] != 0.f;
    });
    rx.setCenterHz(kCenter); rx.setSignalOffset(0); rx.configure(kFs); rx.setSignalOffset(0); rx.setCenterHz(kCenter);
    const size_t chunk = 32768;
    for (size_t i = 0; i < n; i += chunk) rx.feed(x.data() + i, std::min(chunk, n - i));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    MarineVhfTelemetry tel;
    rx.telemetry(tel, 0);
    std::unique_lock<std::mutex> lk(mu);
    // the gated audio is exactly zero while the squelch is closed
    size_t first = a5.size(), last = 0, run = 0, longest = 0;
    for (size_t i = 0; i < a5.size(); i++) if (a5[i] != 0.f) { first = std::min(first, i); last = i; }
    for (size_t i = first; i < last; i++) { run = a5[i] == 0.f ? run + 1 : 0; longest = std::max(longest, run); }
    const double openSec = last > first ? (double)(last - first) / 48000.0 : 0;
    printf("channel 5: %zu samples of audio, open for %.2f s, longest gap inside %.0f ms; %zu calls\n", a5.size(), openSec, 1e3 * (double)longest / 48000.0, tel.calls.size());
    CHECK(openSec > 3.6 && openSec < 5.2, "open for %.2f s of a transmission of %.1f s", openSec, t1 - t0);
    CHECK(longest < 480, "the squelch closed inside the transmission: a gap of %.0f ms", 1e3 * (double)longest / 48000.0);
    size_t calls5 = 0;
    for (const auto& c : tel.calls) calls5 += c.number == 5;
    CHECK(calls5 == 1, "one transmission is one call: %zu", calls5);
    CHECK(open16 == 0, "the bare carrier on 16 opened the squelch (%zu samples)", open16);
    CHECK(open6 == 0, "the weak bare carrier on 6 opened the squelch (%zu samples)", open6);
    lk.unlock();
    printf(fails ? "FAILED\n" : "OK\n");
    return fails ? 1 : 0;
}
