// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The mode registry of sens_sweep: for every mode with a built-in test signal, the clean signal generator, the receiver (set up as the engine sets it
// up) and the measure of "valid output": the receiver's own count of units whose check passed (CRC, Reed-Solomon, LDPC/BCH, FIB CRC ...).
// Pattern and receiver set-up are those of tests/engine/test_iq_modes.cpp.
#pragma once
#include <cstdlib>
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/acars/acars_gen.h"
#include "dect2/atsc/atsc_gen.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/fm/fm_gen.h"
#include "dect2/general/general_rx.h"
#include "dect2/hdr/hdr_rx.h"
#include "dect2/t2/t2.h"
#include "dect2/t2/t2gen.h"
#include "dect2/m17/m17_rx.h"
#include "dect2/m17/m17_tel.h"
#include "dect2/fusion/fusion_rx.h"
#include "dect2/p25p2/p25p2_rx.h"
#include "dect2/p25p2/p25p2_tel.h"
#include "dect2/tetrapol/tetrapol_rx.h"
#include "dect2/tetra/tetra_gen.h"
#include "dect2/tetrapol/tetrapol_tel.h"
#include "dect2/meteor/meteor_rx.h"
#include "dect2/meteor/meteor_tel.h"
#include "dect2/hrpt/hrpt_rx.h"
#include "dect2/hrpt/hrpt_tel.h"
#include "dect2/fy3/fy3_rx.h"
#include "dect2/fy3/fy3_tel.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_tel.h"
#include "dect2/gk2a/gk2a_rx.h"
#include "dect2/fygeo/fygeo_rx.h"
#include "dect2/fygeo/fygeo_tel.h"
#include "dect2/globalstar/globalstar_rx.h"
#include "dect2/globalstar/globalstar_tel.h"
#include "dect2/orbcomm/orbcomm_rx.h"
#include "dect2/orbcomm/orbcomm_tel.h"
#include "dect2/argos/argos_rx.h"
#include "dect2/argos/argos_tel.h"
#include "dect2/sarsat/sarsat_rx.h"
#include "dect2/sarsat/sarsat_tel.h"
#include "dect2/wisun/wisun_rx.h"
#include "dect2/wisun/wisun_tel.h"
#include "dect2/halow/halow_rx.h"
#include "dect2/halow/halow_tel.h"
#include "dect2/zigbee/zigbee_rx.h"
#include "dect2/zigbee/zigbee_tel.h"
#include "dect2/zwave/zwave_rx.h"
#include "dect2/zwave/zwave_tel.h"
#include "dect2/sigfox/sigfox_rx.h"
#include "dect2/sigfox/sigfox_tel.h"
#include "dect2/ble/ble_rx.h"
#include "dect2/ble/ble_tel.h"
#include "dect2/uat/uat_rx.h"
#include "dect2/uat/uat_tel.h"
#include "dect2/flarm/flarm_rx.h"
#include "dect2/adsl/adsl_rx.h"
#include "dect2/rid/rid_rx.h"
#include "dect2/dji/dji_rx.h"
#include "dect2/vdes/vdes_rx.h"
#include "dect2/vdes/vdes_tel.h"
#include "dect2/loraraw/loraraw_rx.h"
#include "dect2/loraraw/loraraw_tel.h"
#include "dect2/wmbus/wmbus_live.h"
#include "dect2/inmc/inmc_rx.h"
#include "dect2/inmc/inmc_tel.h"
#include "dect2/hfdl/hfdl_gen.h"
#include "dect2/pactorhf/pactorhf_rx.h"
#include "dect2/pactorhf/pactorhf_tel.h"
#include "dect2/pactorhf/pactorhf_rx.h"
#include "dect2/pactorhf/pactorhf_tel.h"
#include "dect2/hfdl/hfdl_rx.h"
#include "dect2/hfdl/hfdl_tel.h"
#include "dect2/ndb/ndb_rx.h"
#include "dect2/ndb/ndb_tel.h"
#include "dect2/cw/cw_rx.h"
#include "dect2/cw/cw_tel.h"
#include "dect2/ism/ism_rx.h"
#include "dect2/ism/ism_tel.h"
#include "dect2/cell/cell_rx.h"
#include "dect2/cell/cell_tel.h"
#include "dect2/vor/vor_rx.h"
#include "dect2/vor/vor_tel.h"
#include "dect2/hfdig/hfdig_rx.h"
#include "dect2/hfdig/hfdig_tel.h"
#include "dect2/airband/airband_gen.h"
#include "dect2/airband/airband_rx.h"
#include "dect2/airband/airband_tel.h"
#include "dect2/marine/marine_gen.h"
#include "dect2/marine/marine_rx.h"
#include "dect2/marine/marine_tel.h"
#include "dect2/sitor/sitor_live.h"
#include "dect2/cdr/cdr_rx.h"
#include "dect2/cdr/cdr_tel.h"
#include "dect2/dvbc/dvbc.h"
#include "dect2/dvbc/dvbc_rx.h"
#include "dect2/dvbc/dvbc_tel.h"
#include "dect2/atsc3/atsc3_rx.h"
#include "sens_impair.h"
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace sens {
using namespace dect2;

// GK-2A receivers take their link in the constructor: LRIT (BPSK 128 ksym/s) and HRIT (QPSK 3 Msym/s)
struct Gk2aLritRx : Gk2aReceiver { Gk2aLritRx() : Gk2aReceiver(0) {} };
struct Gk2aHritRx : Gk2aReceiver { Gk2aHritRx() : Gk2aReceiver(1) {} };

struct Metric { double good = 0, bad = 0; };   // cumulative: units with a good check, units that failed theirs

// One receiver instance fed with one trial
struct Session {
    virtual ~Session() = default;
    virtual void feed(const cf32* x, size_t n) = 0;
    virtual Metric poll() = 0;
    virtual void settle() {}     // threaded receivers: give the decoder threads a moment to catch up with what was fed
    virtual void finish() {}     // end of the signal: flush and wait for the decoder threads
    virtual bool goodOnlyGrows() const { return false; }   // poll().good never goes down while the session is fed (a trial may stop once it is enough)
};
using Factory = std::function<std::unique_ptr<Session>(double rate)>;

struct Mode {
    std::string id, name, family;
    int stdMode = 0;
    double rate = 2e6;      // sample rate of the test signal and of the receiver
    double secs = 2;        // signal given to the receiver per trial
    double bwHz = 10e3;     // noise bandwidth the SNR refers to
    double mhz = 100;       // carrier frequency (turns radio ppm into Hz)
    double echoUs = 5;      // delay of the 2 path echo (about half the mode's guard interval / symbol)
    double fdHz = 10;       // Doppler of the fading profiles
    double snrHi = 30;      // where a sweep starts
    double pnHz = 50;       // linewidth of the phase noise scenarios (a mode with a narrow subcarrier spacing needs a realistic one)
    int maxJobs = 8;        // trials at once (big receivers hold a lot of memory)
    bool heavy = false;     // needs tens of seconds of signal: only with --heavy
    std::function<Sig(size_t n)> gen;   // the clean signal, noise free; at least n samples
    Factory make;
};

inline double g_cleanSnrDb = 120;   // the noise-free signal; the clean-signal probe (tests/sens/probe_clean.cpp) sets it lower to see which generators use SynthConfig::snrDb
inline Sig clean(int stdMode, SynthConfig c, double rate, size_t n) {
    c.snrDb = g_cleanSnrDb;
    auto s = makeModeSynth(stdMode, c, rate);
    Sig v(n);
    if (!s) return v;
    for (size_t o = 0; o < n; o += 65536) s->generate(v.data() + o, std::min<size_t>(65536, n - o));
    return v;
}
inline void scaleTo(Sig& v, double rms) {
    const double r = std::sqrt(std::max(1e-30, meanPower(v.data(), v.size())));
    const float g = (float)(rms / r);
    for (auto& x : v) x *= g;
}

template <class Rx, class Tel>
struct Sess : Session {
    Rx rx;
    std::function<Metric(const Tel&)> measure;
    std::function<void(Rx&)> fin;
    bool threaded = false, grows = false;
    bool goodOnlyGrows() const override { return grows; }
    Metric poll() override { Tel t; rx.telemetry(t, 0); return measure(t); }
    void feed(const cf32* x, size_t n) override { rx.feed(x, n); }
    void settle() override {
        if (!threaded) return;
        Metric last = poll();
        for (int i = 0, still = 0; i < 40 && still < 3; i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            const Metric m = poll();
            still = (m.good == last.good && m.bad == last.bad) ? still + 1 : 0;
            last = m;
        }
    }
    void finish() override {
        if constexpr (requires { rx.flush(); }) rx.flush();
        if (threaded) {
            Metric last = poll();
            for (int i = 0, still = 0; i < 1000 && still < 60; i++) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                const Metric m = poll();
                still = (m.good == last.good && m.bad == last.bad) ? still + 1 : 0;
                last = m;
            }
        }
        if (fin) fin(rx);
    }
};

template <class Tel>
Metric blocks(const Tel& t) { return {(double)t.blocksOk, (double)t.blocksBad}; }

// blocksOk only counts up (configure and reset requests clear it, never fed samples); NDB recounts its idents, so it is left out
template <class Rx, class Tel>
bool countsOnlyUp(const std::function<Metric(const Tel&)>& measure) {
    if constexpr (std::is_same_v<Rx, NdbReceiver> || !requires(const Tel& t) { t.blocksOk; t.blocksBad; }) return false;
    else { auto f = measure.template target<Metric (*)(const Tel&)>(); return f && *f == &blocks<Tel>; }
}

template <class Rx, class Tel>
Factory factory(std::function<void(Rx&, double)> prep, std::function<Metric(const Tel&)> measure, bool threaded = false, std::function<void(Rx&)> fin = nullptr) {
    return [=](double rate) -> std::unique_ptr<Session> {
        auto s = std::make_unique<Sess<Rx, Tel>>();
        s->measure = measure; s->threaded = threaded; s->fin = fin; s->grows = countsOnlyUp<Rx, Tel>(measure);
        prep(s->rx, rate);
        return s;
    };
}

// the usual set-up: silent, configured, the tune offset of the mode mixed out as the engine does for a radio
template <class Rx>
void prepGeneric(Rx& rx, double rate, int stdMode) {
    if constexpr (requires { rx.setSilent(true); }) rx.setSilent(true);
    rx.configure(rate);
    const ModeTuning* mt = modeTuning(stdMode);
    if (mt && mt->tuneOffsetHz != 0) {
        if constexpr (requires { rx.setSignalOffset(0.0); }) rx.setSignalOffset(-mt->tuneOffsetHz);
    }
    if constexpr (requires { rx.setCenterHz(0.0); }) rx.setCenterHz(mt ? mt->defMhz * 1e6 : 0.0);
}

// Power of the strongest sinusoid within +-searchHz of hz in x (mean removed, n samples at 48 kHz). A sample clock error of a few tens of ppm moves
// the 1 kHz test tone by a few hundredths of a hertz; measured at exactly 1000.000 Hz the tone leaks into "everything else" and the audio
// SNR is capped at about 27 dB, which made the 20 dB criterion fail early and read as a loss of sensitivity (FM: 7 dB, with 50 ppm).
inline double tonePower(const float* x, size_t n, double mean, double hz, double searchHz = 1.5) {
    auto at = [&](double f) {
        std::complex<double> c = 0, r = 1; const std::complex<double> st = std::polar(1.0, -2 * M_PI * f / 48000.0);
        for (size_t i = 0; i < n; i++) { c += (x[i] - mean) * r; r *= st; if ((i & 1023) == 1023) r = std::polar(1.0, -2 * M_PI * f * (double)(i + 1) / 48000.0); }
        return 2 * std::norm(c / (double)n);
    };
    double best = at(hz), bf = hz;
    for (double f = hz - searchHz; f <= hz + searchHz + 1e-9; f += 0.2) { const double v = at(f); if (v > best) { best = v; bf = f; } }
    for (double f = bf - 0.2; f <= bf + 0.2 + 1e-9; f += 0.02) { const double v = at(f); if (v > best) best = v; }
    return best;
}

// FM audio: the 1 kHz tone against everything else over the last half second of the left channel (the 3 kHz tone of the right channel leaking
// over is not noise). "Valid" = at least 20 dB.
struct FmAudio : Session {
    FmReceiver rx;
    std::vector<float> l;
    explicit FmAudio(double rate) {
        rx.setSilent(true);
        rx.configure(rate);
        rx.setAudioTap([this](const float* L, const float*, size_t n) { l.insert(l.end(), L, L + n); });
    }
    void feed(const cf32* x, size_t n) override { rx.feed(x, n); }
    Metric poll() override {
        const size_t n = 24000;
        if (l.size() < n) return {0, 0};
        const float* x = l.data() + l.size() - n;
        double mean = 0, tot = 0;
        for (size_t i = 0; i < n; i++) mean += x[i];
        mean /= (double)n;
        for (size_t i = 0; i < n; i++) tot += (x[i] - mean) * (x[i] - mean);
        tot /= (double)n;
        auto tone = [&](double hz) { return tonePower(x, n, mean, hz); };
        const double p1 = tone(1000), p3 = tone(3000);
        const double snr = 10 * std::log10(std::max(1e-15, p1) / std::max(1e-15, tot - p1 - p3));
        return {snr >= 20 ? 1.0 : 0.0, snr >= 20 ? 0.0 : 1.0};
    }
};

// AM / SSB through the general receiver: the 1 kHz tone of the synthetic station against everything else over the last half second
// ("valid" = at least 20 dB). det: the AM detector (GeneralReceiver::setAmDetector).
struct GeneralAudio : Session {
    GeneralReceiver rx;
    std::vector<float> a;
    GeneralAudio(double rate, int demod, int det) {
        rx.setSilent(true);
        rx.configure(rate);
        const ModeTuning* mt = modeTuning(57);
        rx.setSignalOffset(mt ? -mt->tuneOffsetHz : 0.0);
        rx.setDemod(demod);
        rx.setWidthHz(generalDefaultWidth(demod));
        rx.setSquelch(false, false, -100);
        rx.setAmDetector(det);
        rx.setAudioTap([this](const float* x, size_t n) { a.insert(a.end(), x, x + n); });
    }
    void feed(const cf32* x, size_t n) override { rx.feed(x, n); }
    Metric poll() override {
        const size_t n = 24000;
        if (a.size() < n) return {0, 0};
        const float* x = a.data() + a.size() - n;
        double mean = 0, tot = 0;
        for (size_t i = 0; i < n; i++) mean += x[i];
        mean /= (double)n;
        for (size_t i = 0; i < n; i++) tot += (x[i] - mean) * (x[i] - mean);
        tot /= (double)n;
        const double p1 = tonePower(x, n, mean, 1000.0);
        const double snr = 10 * std::log10(std::max(1e-15, p1) / std::max(1e-15, tot - p1));
        return {snr >= 20 ? 1.0 : 0.0, snr >= 20 ? 0.0 : 1.0};
    }
};

// every mode of the registry (sens_modes.cpp: compiled once into onair_sens_modes; it was compiled again in each of the 15 sensitivity tests, 50-60 s each)
std::vector<Mode> allModes();

} // namespace sens
