// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What eight wireless microphones in 10 Msps cost the finder, all threads together, against a chain of dependent products timed in the same
// program (as tests/isdbt/test_isdbt_cost.cpp). And that the shared filter bank gives a microphone what a filter of its own gives it: while
// others come and go, over a move of its mixer and over a retune of the span.
#include "../../core/src/chanvoice/chv_mic.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include "dect2/chanvoice/chv_rx.h"
#include "dect2/chanvoice/chv_tel.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;

static constexpr double kPi = 3.14159265358979323846;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static void cost() {
    const double rate = 10e6, chain = chainNs();
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, 0.02f);
    std::vector<cf32> x(1 << 21);   // 0.21 s, again and again
    for (cf32& v : x) { v.real(g(rng)); v.imag(g(rng)); }
    for (int m = 0; m < 8; m++) {
        const double cycles = std::round((-3.2e6 + 800e3 * m + 13e3) * (double)x.size() / rate), tones = std::round(1000.0 * (double)x.size() / rate);
        for (size_t i = 0; i < x.size(); i++) {
            const double t = (double)i / (double)x.size(), turns = cycles * t, a = 2 * kPi * (turns - std::floor(turns)) + 20.0 * std::sin(2 * kPi * tones * t);
            x[i] += cf32((float)(0.05 * std::cos(a)), (float)(0.05 * std::sin(a)));
        }
    }
    ChanVoiceReceiver rx;
    rx.setService(chv::Service::Mic); rx.setSilent(true); rx.configure(rate); rx.setCenterHz(590e6);
    double cpu = 0, n = 0;
    for (int k = 0; k < 14; k++) {
        const double t0 = processCpuSecs();
        for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], 16384);
        if (k >= 4) { cpu += processCpuSecs() - t0; n += (double)x.size(); }
    }
    ChvTelemetry tel;
    rx.telemetry(tel, 0);
    const double r = cpu * 1e9 / n / chain;
    printf("  one product %.2f ns; a sample with eight microphones costs %.1f products (%zu found)\n", chain, r, tel.mics.size());
    CHECK(tel.mics.size() == 8, "%zu microphones found", tel.mics.size());
#if defined(__APPLE__) && defined(__arm64__)
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(r < 28 * room, "a sample costs %.1f products", r);   // measured on a Mac: 15, and 43 with a filter for each microphone over the whole span
}

// a tone 20 kHz above the microphone's place: its phase in the output runs on evenly, and one 120 kHz away is stopped
static void bank(double rate) {
    chv::MicBank b;
    CHECK(b.configure(rate, 192000, 160000), "no bank at %.3f Msps", rate / 1e6);
    if (!b.usable()) return;
    const double place = 0.21 * rate + 1234.5, move = 7000, tune = 200e3;
    double turns = 0, f = place + 20e3;
    auto block = [&](size_t n) { std::vector<cf32> x(n); for (cf32& v : x) { v = cf32((float)std::cos(2 * kPi * turns), (float)std::sin(2 * kPi * turns)); turns += f / rate; turns -= std::floor(turns); } return x; };
    std::vector<cf32> out, other, off;
    const std::vector<cf32> past = block((size_t)(rate * 0.05));
    auto t = b.open(place, past.data(), past.size(), out);
    auto away = b.open(place + 140e3, past.data(), past.size(), off);
    const size_t early = out.size();
    CHECK(early > 8500, "%zu samples from the past", early);
    std::unique_ptr<chv::MicBank::Tap> guest;
    std::vector<size_t> steps;   // the output when the mixer moved and when the span did: what still waits then (the resampler gives 384 at once at some rates and holds up to two such parts) and the filters' own length are left out
    for (int k = 0; k < 40; k++) {
        if (k == 8) guest = b.open(-place, nullptr, 0, other);
        if (k == 16) guest.reset();
        if (k == 24) { b.setShift(*t, place + move); steps.push_back(out.size()); }
        std::vector<chv::MicBank::Tap*> taps{t.get(), away.get()};
        std::vector<std::vector<cf32>*> outs{&out, &off};
        if (guest) { taps.push_back(guest.get()); outs.push_back(&other); }
        if (k == 32) { b.retune(tune, taps); f -= tune; steps.push_back(out.size()); }
        const std::vector<cf32> x = block((size_t)(rate * 0.0037) + (size_t)k);
        b.process(x.data(), x.size(), taps, outs);
    }
    CHECK(std::fabs((double)out.size() / 192000 - 0.05 - 40 * 0.0037) < 0.005, "%zu samples out", out.size());
    double worst = 0, amp = 0, leak = 0;
    auto settling = [&](size_t i) { for (size_t s : steps) if (i + 2 > s && i < s + 900) return true; return false; };
    for (size_t i = 200; i + 1 < out.size(); i++) {
        if (settling(i)) continue;
        const double hz = std::arg(out[i + 1] * std::conj(out[i])) * 192000 / (2 * kPi);
        const double want = i < steps[0] ? 20e3 : 20e3 - move;
        worst = std::max(worst, std::fabs(hz - want));
        amp = std::max(amp, std::fabs((double)std::abs(out[i]) - 1));
    }
    for (size_t i = 200; i < off.size(); i++) if (!settling(i)) leak = std::max(leak, (double)std::abs(off[i]));
    printf("  %.3f Msps: frequency within %.1f Hz, level within %.5f, 120 kHz away %.1f dB\n", rate / 1e6, worst, amp, 20 * std::log10(leak + 1e-12));
    CHECK(worst < 60, "the frequency is off by %.1f Hz", worst);
    CHECK(amp < 0.003, "the level is off by %.5f", amp);
    CHECK(leak < 1e-3, "120 kHz away: %.1f dB", 20 * std::log10(leak));
}

int main() {
    for (double r : {2.4e6, 2.5e6, 6.144e6, 10e6, 20e6}) bank(r);
    chv::MicBank b;
    CHECK(!b.configure(1e6, 192000, 160000), "a bank at 1 Msps");
    cost();
    return testSummary("chanvoice mic cost");
}
