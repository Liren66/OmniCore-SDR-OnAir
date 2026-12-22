// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// General receiver, AM, #988: after the radio retunes to another station (the dial offset stays) the sound is the new station only. The first
// station (1000 Hz tone, a keyed station beside it) is on the dial, then the input switches to the second (700 Hz tone) at the same
// offset; the audio just after the switch must hold 700 Hz and next to nothing at 1000 Hz. Run for the plain envelope detector, Auto
// quality (the AM processor, which keeps a carrier lock, notches, a noise estimate and queued audio of the old station) and the sync detector.
#include "dect2/general/general_rx.h"
#include "dect2/general/general_tel.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "dect2/common/mathconst.h"
using namespace dect2;
#include "../common/test_util.h"

using dect2::math::kPi;
constexpr double kRate = 250000;

// Station A (1000 Hz tone, with a keyed station 5 kHz above it) then station B (700 Hz tone) on the SAME channel offset: what a hardware
// retune looks like to the receiver, the radio's centre moves and the dial's offset stays 0.
static std::vector<cf32> make(double secsA, double secsB) {
    const size_t na = (size_t)(secsA * kRate), n = na + (size_t)(secsB * kRate);
    std::vector<cf32> x(n);
    std::mt19937 rng(5);
    std::normal_distribution<float> nd(0, 1);
    for (size_t i = 0; i < n; i++) {
        const double t = i / kRate;
        cf32 v;
        if (i < na) {
            v = std::polar((float)(0.2 * (1 + 0.6 * std::sin(2 * kPi * 1000 * t))), 0.f);
            v += std::polar((float)(0.6 * (1 + 0.7 * std::sin(2 * kPi * 2300 * t) * std::sin(2 * kPi * 3 * t))), (float)(2 * kPi * 5000 * t));
        } else {
            v = std::polar((float)(0.2 * (1 + 0.6 * std::sin(2 * kPi * 700 * t))), 0.f);
        }
        v += cf32(0.002f * nd(rng), 0.002f * nd(rng));
        x[i] = v;
    }
    return x;
}

static double tonePow(const std::vector<float>& a, double f) {
    double c = 0, s = 0;
    for (size_t i = 0; i < a.size(); i++) { const double w = 2 * kPi * f * (double)i / kGeneralAudioRate; c += a[i] * std::cos(w); s += a[i] * std::sin(w); }
    c *= 2.0 / a.size(); s *= 2.0 / a.size();
    return 0.5 * (c * c + s * s);
}

// the audio from 40 ms to 190 ms after the retune: what the receiver still held of station A shows here, not later
static std::vector<float> run(int det, bool autoQ, bool tellRetune) {
    const double stationA = 6, stationB = 1;
    const auto x = make(stationA, stationB);
    GeneralReceiver r;
    r.configure(kRate);
    r.setSignalOffset(0);
    r.setCenterHz(100.0e6);   // where the radio starts
    r.setSilent(true);
    r.setDemod(GenAm);
    r.setWidthHz(9000);
    r.setSquelch(false, false, -100);
    r.setAmDetector(det);
    r.setAmAuto(autoQ);
    std::vector<float> a;
    size_t atCut = 0;
    r.setAudioTap([&](const float* p, size_t n) { a.insert(a.end(), p, p + n); });
    const size_t cut = (size_t)(stationA * kRate);
    for (size_t i = 0; i < x.size(); i += 2500) {
        if (i == cut) { atCut = a.size(); if (tellRetune) r.setCenterHz(100.2e6); }   // what Engine::placeReceiver does on a moved retune
        r.feed(x.data() + i, std::min<size_t>(2500, x.size() - i));
    }
    const size_t s = atCut + (size_t)(0.04 * kGeneralAudioRate), len = (size_t)(0.15 * kGeneralAudioRate);
    if (a.size() < s + len) return {};
    return std::vector<float>(a.begin() + s, a.begin() + s + len);
}

// The exact check: a receiver that heard station A and was then retuned (setCenterHz, as Engine::placeReceiver does on a moved radio centre) must
// behave on station B like a receiver that was made fresh at the new centre, sample for sample, telemetry included. Station A holds a carrier
// 300 Hz off the dial, a 3 kHz whistle and a speech-like tone, so the carrier lock, the notches, the noise estimate and the leveler are all
// loaded with A when the retune comes; any of it surviving shows as a difference in B's sound.
static std::vector<cf32> stationA(double secs) {
    const size_t n = (size_t)(secs * kRate);
    std::vector<cf32> x(n);
    std::mt19937 rng(11);
    std::normal_distribution<float> nd(0, 1);
    for (size_t i = 0; i < n; i++) {
        const double t = i / kRate;
        cf32 v = std::polar((float)(0.25 * (1 + 0.7 * std::sin(2 * kPi * 1000 * t) * std::sin(2 * kPi * 2.5 * t))), (float)(2 * kPi * 300 * t));
        v += std::polar(0.08f, (float)(2 * kPi * 3000 * t));
        v += cf32(0.01f * nd(rng), 0.01f * nd(rng));
        x[i] = v;
    }
    return x;
}
static std::vector<cf32> stationB(double secs) {
    const size_t n = (size_t)(secs * kRate);
    std::vector<cf32> x(n);
    std::mt19937 rng(12);
    std::normal_distribution<float> nd(0, 1);
    for (size_t i = 0; i < n; i++) {
        const double t = i / kRate;
        cf32 v = std::polar((float)(0.1 * (1 + 0.5 * std::sin(2 * kPi * 700 * t))), (float)(2 * kPi * -120 * t));
        v += cf32(0.003f * nd(rng), 0.003f * nd(rng));
        x[i] = v;
    }
    return x;
}

struct Heard { std::vector<float> a; GeneralTelemetry t; bool tel = false; size_t atCut = 0; };

static Heard heard(int det, bool autoQ, bool preheard) {
    const auto xa = stationA(6), xb = stationB(2);
    GeneralReceiver r;
    r.configure(kRate);
    r.setSignalOffset(0);
    r.setCenterHz(100.0e6);
    r.setSilent(true);
    r.setDemod(GenAm);
    r.setWidthHz(9000);
    r.setSquelch(false, false, -100);
    r.setAmDetector(det);
    r.setAmAuto(autoQ);
    Heard h;
    r.setAudioTap([&](const float* p, size_t n) { h.a.insert(h.a.end(), p, p + n); });
    if (preheard) {
        for (size_t i = 0; i < xa.size(); i += 2500) r.feed(xa.data() + i, std::min<size_t>(2500, xa.size() - i));
        h.atCut = h.a.size();
        r.setCenterHz(100.2e6);   // the radio retunes: what Engine::placeReceiver does
    } else {
        r.setCenterHz(100.2e6);   // a receiver made fresh at the new centre
    }
    for (size_t i = 0; i < xb.size(); i += 2500) r.feed(xb.data() + i, std::min<size_t>(2500, xb.size() - i));
    h.tel = r.telemetry(h.t, 0);
    return h;
}

static void sameAsFresh(int det, bool autoQ, const char* name) {
    const Heard r1 = heard(det, autoQ, true), r2 = heard(det, autoQ, false);
    const size_t skip = (size_t)(0.02 * kGeneralAudioRate);   // a short settling window
    const size_t n1 = r1.a.size() - r1.atCut, n2 = r2.a.size();
    CHECK(n1 == n2, "%s: retuned receiver gave %zu samples for station B, a fresh one %zu", name, n1, n2);
    double worst = 0;
    for (size_t i = skip; i < std::min(n1, n2); i++) worst = std::max(worst, (double)std::fabs(r1.a[r1.atCut + i] - r2.a[i]));
    printf("retune vs fresh, %-14s worst sample difference %.3g\n", name, worst);
    CHECK(worst < 1e-6, "%s: retuned receiver still differs from a fresh one by %.3g", name, worst);
    CHECK(r1.tel && r2.tel, "%s: telemetry missing", name);
    if (r1.tel && r2.tel) {
        CHECK(r1.t.amActive == r2.t.amActive && r1.t.amLocked == r2.t.amLocked && r1.t.amStatus == r2.t.amStatus && r1.t.amDetector == r2.t.amDetector,
              "%s: AM status differs: retuned '%s' locked %d, fresh '%s' locked %d", name, r1.t.amStatus.c_str(), (int)r1.t.amLocked, r2.t.amStatus.c_str(), (int)r2.t.amLocked);
        // the readouts are snapshots a little apart (their smoothing is not at the same sample), so a hair of slack; station A's leftovers show as
        // 420 Hz and 9 dB
        CHECK(std::fabs(r1.t.amCarrierHz - r2.t.amCarrierHz) < 0.05 && std::fabs(r1.t.amBandwidthHz - r2.t.amBandwidthHz) < 1e-3 &&
              std::fabs(r1.t.amSnrDb - r2.t.amSnrDb) < 0.5, "%s: AM telemetry differs: carrier %.4f vs %.4f Hz, bandwidth %.3f vs %.3f, SNR %.4f vs %.4f", name,
              r1.t.amCarrierHz, r2.t.amCarrierHz, r1.t.amBandwidthHz, r2.t.amBandwidthHz, r1.t.amSnrDb, r2.t.amSnrDb);
        CHECK(r1.t.state == r2.t.state && r1.t.dataValid == r2.t.dataValid, "%s: state differs (%d vs %d)", name, r1.t.state, r2.t.state);
    }
}

int main() {
    const struct { int det; bool autoQ; const char* name; } cases[] = {{0, false, "envelope"}, {0, true, "Auto quality"}, {1, false, "sync detector"}};
    for (const auto& c : cases) {
        const auto a = run(c.det, c.autoQ, true);
        const double wanted = tonePow(a, 700), old = tonePow(a, 1000);
        const double ratio = 10 * std::log10(std::max(1e-15, old) / std::max(1e-15, wanted));
        printf("retune, %-14s new station %.3g  old station %.3g  (%.1f dB)\n", c.name, wanted, old, ratio);
        CHECK(wanted > 1e-5, "%s: the new station is heard (%.3g)", c.name, wanted);
        CHECK(ratio < -20, "%s: the old station is still in the sound, %.1f dB below the new one", c.name, ratio);
    }
    sameAsFresh(0, false, "envelope");
    sameAsFresh(0, true, "Auto quality");
    sameAsFresh(1, false, "sync detector");
    return testSummary("general_retune");
}
