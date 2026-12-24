// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, any raster: the sound on a carrier of its own (atv_nbtv_sound.h). The carrier is demodulated back here: WFM and AM give the
// programme's tone at its level, the carrier stays in its band, the sound timing delays the sound, and the picture synth carries it beside the picture.
#include "dect2/atv/atv_gen.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_nbtv_sound.h"
#include "dect2/atv/atv_rx.h"
#include "dect2/source/source.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>

using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static const double kPi = 3.14159265358979323846;

static std::vector<cf32> make(const NbtvSoundConfig& c, double sec) {
    std::vector<cf32> x((size_t)(sec * c.rate));
    NbtvSoundGen g(c);
    for (size_t at = 0; at < x.size(); at += 1000) g.add(&x[at], std::min<size_t>(1000, x.size() - at));
    return x;
}

// the instantaneous frequency against the carrier at offset, Hz
static std::vector<double> fmDemod(const std::vector<cf32>& x, double off, double rate) {
    std::vector<double> f(x.size(), 0.0);
    std::complex<double> prev(1, 0);
    for (size_t n = 0; n < x.size(); n++) {
        const std::complex<double> z = std::complex<double>(x[n]) * std::polar(1.0, -2 * kPi * off * (double)n / rate);
        f[n] = std::arg(z * std::conj(prev)) * rate / (2 * kPi);
        prev = z;
    }
    return f;
}

// zero crossings over [a, b) seconds -> frequency of a tone
static double toneHz(const std::vector<double>& y, double rate, double a, double b) {
    int z = 0;
    const size_t i0 = (size_t)(a * rate), i1 = std::min(y.size(), (size_t)(b * rate));
    for (size_t i = i0 + 1; i < i1; i++) if ((y[i - 1] < 0) != (y[i] < 0)) z++;
    return z / 2.0 / (b - a);
}

static double peakAbs(const std::vector<double>& y, double rate, double a, double b) {
    double m = 0;
    for (size_t i = (size_t)(a * rate); i < std::min(y.size(), (size_t)(b * rate)); i++) m = std::max(m, std::fabs(y[i]));
    return m;
}

// the fraction of the power within [lo, hi] Hz, by a plain DFT of n samples
static double powerIn(const std::vector<cf32>& x, double rate, double lo, double hi, size_t n) {
    double in = 0, tot = 0;
    for (size_t k = 0; k < n; k++) {
        std::complex<double> s = 0;
        for (size_t i = 0; i < n; i++) s += std::complex<double>(x[i]) * std::polar(1.0, -2 * kPi * (double)k * (double)i / (double)n);
        const double p = std::norm(s), f = (k < n / 2 ? (double)k : (double)k - (double)n) * rate / (double)n;
        tot += p;
        if (f >= lo && f <= hi) in += p;
    }
    return tot > 0 ? in / tot : 0;
}

static void wfm() {
    NbtvSoundConfig c;
    c.mod = kNbtvSoundWfm; c.rate = 400e3; c.offsetHz = 30e3; c.devHz = 25e3; c.audioBwHz = 5e3; c.preemphUs = 0; c.level = 0.2;
    const auto x = make(c, 0.6);
    const auto f = fmDemod(x, c.offsetHz, c.rate);
    const double hz = toneHz(f, c.rate, 0.1, 0.6);
    CHECK(std::fabs(hz - 1000) < 10, "WFM: the tone comes back at %.1f Hz, wanted 1000", hz);
    const double pk = peakAbs(f, c.rate, 0.1, 0.6);
    CHECK(pk > 0.45 * c.devHz && pk < 0.56 * c.devHz, "WFM: the tone at half scale swings %.0f Hz, wanted about %.0f", pk, 0.5 * c.devHz);
    double amax = 0, amin = 9;
    for (size_t i = 1000; i < x.size(); i++) { amax = std::max(amax, (double)std::abs(x[i])); amin = std::min(amin, (double)std::abs(x[i])); }
    CHECK(std::fabs(amax - c.level) < 1e-3 && std::fabs(amin - c.level) < 1e-3, "WFM: the envelope is not constant (%.4f .. %.4f)", amin, amax);
    const double w = nbtvSoundWidthHz(c);
    CHECK(std::fabs(w - 60e3) < 1, "WFM: Carson width %.0f Hz, wanted 60000", w);
    const double frac = powerIn(x, c.rate, c.offsetHz - w / 2, c.offsetHz + w / 2, 2000);
    CHECK(frac > 0.98, "WFM: only %.3f of the power is within the carrier's %.0f kHz", frac, w / 1e3);
}

static void am() {
    NbtvSoundConfig c;
    c.mod = kNbtvSoundAm; c.rate = 200e3; c.offsetHz = -20e3; c.depth = 0.8; c.audioBwHz = 4e3; c.level = 0.2;
    const auto x = make(c, 0.6);
    std::vector<double> env(x.size());
    for (size_t i = 0; i < x.size(); i++) env[i] = std::abs(x[i]);
    double emax = 0, emin = 9, mean = 0;
    const size_t i0 = (size_t)(0.1 * c.rate), i1 = (size_t)(0.6 * c.rate);
    for (size_t i = i0; i < i1; i++) { emax = std::max(emax, env[i]); mean += env[i]; }
    mean /= (double)(i1 - i0);
    for (size_t i = i0; i < (size_t)(0.7 * c.rate) && i < i1; i++) emin = std::min(emin, env[i]);
    CHECK(emax <= c.level + 1e-6, "AM: the peak %.4f is above the level %.4f", emax, c.level);
    const double ratio = emax / std::max(1e-9, emin);
    CHECK(std::fabs(ratio - 1.4 / 0.6) < 0.12, "AM: the envelope swings %.3f : 1, wanted %.3f (depth 0.8 of a half-scale tone)", ratio, 1.4 / 0.6);
    std::vector<double> ac(env.size());
    for (size_t i = 0; i < env.size(); i++) ac[i] = env[i] - mean;
    const double hz = toneHz(ac, c.rate, 0.1, 0.6);
    CHECK(std::fabs(hz - 1000) < 10, "AM: the tone comes back at %.1f Hz", hz);
    const double frac = powerIn(x, c.rate, c.offsetHz - 4.5e3, c.offsetHz + 4.5e3, 2000);
    CHECK(frac > 0.98, "AM: only %.3f of the power is within the carrier's 8 kHz", frac);
}

static void timing() {
    CHECK(nbtvAudioDelaySec(250) == 0.25 && nbtvVideoDelaySec(250) == 0, "sound timing +250 ms: the sound 0.25 s later, the picture not");
    CHECK(nbtvAudioDelaySec(-400) == 0 && nbtvVideoDelaySec(-400) == 0.4, "sound timing -400 ms: the picture 0.4 s later, the sound not");
    NbtvSoundConfig c;
    c.mod = kNbtvSoundWfm; c.rate = 200e3; c.offsetHz = 25e3; c.devHz = 20e3; c.preemphUs = 0; c.delaySec = 0.2;
    c.pull = [ph = 0.0](float* st, int n) mutable {   // a programme from the input: 440 Hz
        for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.6f * (float)std::sin(ph); ph += 2 * kPi * 440 / 48000; }
        return n;
    };
    const auto f = fmDemod(make(c, 0.6), c.offsetHz, c.rate);
    const double early = peakAbs(f, c.rate, 0.02, 0.18), late = peakAbs(f, c.rate, 0.3, 0.6);
    CHECK(early < 0.01 * c.devHz, "sound timing: %.0f Hz of swing before the delay is over", early);
    CHECK(late > 0.5 * c.devHz, "sound timing: the programme does not start after the delay (%.0f Hz)", late);
    const double hz = toneHz(f, c.rate, 0.3, 0.6);
    CHECK(std::fabs(hz - 440) < 8, "the input's 440 Hz comes back at %.1f Hz", hz);
}

// the picture synth with the sound carrier beside it: the picture is unchanged below, the sound appears at its offset
static void withPicture() {
    SynthConfig s;
    s.modeOpt[0] = 13; s.modeOpt[1] = 32; s.modeVal[0] = 12.5; s.snrDb = 200;
    const double rate = 250e3;
    AtvGenConfig plain, snd;
    snd.nbtvSound.mod = kNbtvSoundWfm; snd.nbtvSound.offsetHz = 40e3; snd.nbtvSound.devHz = 10e3; snd.nbtvSound.audioBwHz = 3e3;
    auto a = makeAtvSynth(s, rate, plain), b = makeAtvSynth(s, rate, snd);
    CHECK(a && b, "no narrow band TV synth");
    if (!a || !b) return;
    std::vector<cf32> xa(50000), xb(50000);
    a->generate(xa.data(), xa.size()); b->generate(xb.data(), xb.size());
    std::vector<cf32> d(xa.size());
    for (size_t i = 0; i < d.size(); i++) d[i] = xb[i] - xa[i];
    const double frac = powerIn(std::vector<cf32>(d.begin() + 10000, d.begin() + 12000), rate, 40e3 - 13e3, 40e3 + 13e3, 2000);
    CHECK(frac > 0.98, "the sound carrier is not where it was put beside the picture (%.3f of it at 40 kHz)", frac);
    double e = 0;
    for (const auto& v : d) e += std::norm(v);
    CHECK(e > 1e-3, "the sound carrier adds nothing to the picture's signal");
}

// The receiver plays the sound carrier with the picture: found by itself, in WFM or AM, in every modulation of the picture; also where OnAir would
// not have put it (elsewhere), and nothing is heard when there is none
struct RxCase { const char* name; int lines, mod, snd; double cfo, elsewhere, cnr, minSnr; };
static void received(const RxCase& k) {
    NbtvRfConfig g;
    g.fmt = nbtvMechanical(k.lines, 12.5); g.fmt.vertical = false; g.fmt.aspect = 4.0 / 3;
    g.mod = k.mod; g.fm = k.mod == kNbtvFm; g.rate = 1e6; g.cnrDb = k.cnr; g.cfoHz = k.cfo; g.devHz = 5000;
    NbtvRadioOpts o; o.mod = k.mod; o.devHz = g.devHz;
    AtvNbtvRfGen pic(g);
    NbtvSoundConfig s;
    s.mod = k.snd; s.rate = g.rate;
    s.offsetHz = k.cfo + k.elsewhere + nbtvSoundAutoOffsetHz(nbtvWidthHz(g.fmt, o), k.mod, nbtvSoundWidthHz(s));
    s.pull = [ph = 0.0](float* st, int n) mutable {
        for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(ph); ph += 2 * kPi * 1000 / 48000; }
        return n;
    };
    NbtvSoundGen snd(s);
    AtvReceiver rx;
    rx.setSilent(true);
    std::vector<float> heard;
    rx.setAudioTap([&](const float* l, const float*, size_t n) { heard.insert(heard.end(), l, l + n); });
    rx.setRaster(g.fmt.syncFrac * 100, g.fmt.blackLevel * 100, g.fmt.aspect);
    rx.setNbtv(k.lines, 12.5, g.devHz / 1e3, false);
    rx.setNbtvRadio(o);
    rx.setModulation(g.fm ? 3 : 2);
    rx.configure(g.rate);
    std::vector<cf32> b(32768);
    AtvTelemetry t; uint64_t seq = 0;
    const double secs = k.elsewhere != 0 || k.snd == kNbtvSoundOff ? 7 : 4.5;
    for (double d = 0; d < secs * g.rate; d += (double)b.size()) {
        pic.generate(b.data(), b.size());
        if (k.snd != kNbtvSoundOff) snd.add(b.data(), b.size());
        rx.feed(b.data(), b.size());
        if (rx.telemetry(t, seq)) seq = t.seq;
    }
    if (k.snd == kNbtvSoundOff) {
        double pw = 0; for (float v : heard) pw = std::max(pw, (double)std::fabs(v));
        printf("%-34s sound %d, loudest %.4f\n", k.name, (int)t.soundPresent, pw);
        CHECK(!t.soundPresent && pw < 0.01, "%s: something is heard (%.3f) without a sound carrier", k.name, pw);
        return;
    }
    const size_t n = 24000;
    double e = 0, si = 0, co = 0;
    if (heard.size() >= n) for (size_t i = 0; i < n; i++) {
        const double v = heard[heard.size() - n + i], w = 2 * kPi * 1000 * (double)i / 48000;
        e += v * v; si += v * std::sin(w); co += v * std::cos(w);
    }
    e /= (double)n; si *= 2.0 / (double)n; co *= 2.0 / (double)n;
    const double amp = std::hypot(si, co), snr = 10 * std::log10(0.5 * amp * amp / std::max(1e-12, e - 0.5 * amp * amp));
    printf("%-34s %s at %+.2f kHz  tone %.3f  SNR %.1f dB  picture %d\n", k.name, t.soundSystem.c_str(), t.soundSpacingMhz * 1e3, amp, snr, t.state);
    CHECK(t.state == 2, "%s: the picture is not locked (%d)", k.name, t.state);
    CHECK(t.soundPresent && t.soundSystem == (k.snd == kNbtvSoundAm ? "AM" : "FM"), "%s: the sound is '%s' (%d)", k.name, t.soundSystem.c_str(), (int)t.soundPresent);
    CHECK(std::fabs(amp - 0.5) < 0.05 && snr > k.minSnr, "%s: the tone comes back at %.3f (sent 0.5), %.1f dB over the rest (at least %.1f)", k.name, amp, snr, k.minSnr);
}

int main() {
    wfm();
    am();
    timing();
    withPicture();
    const RxCase cases[] = {
        {"32 lines AM, WFM sound", 32, kNbtvAm, kNbtvSoundWfm, 300, 0, 35, 35}, {"32 lines AM, AM sound", 32, kNbtvAm, kNbtvSoundAm, 300, 0, 45, 20},
        {"32 lines LSB, WFM sound", 32, kNbtvLsb, kNbtvSoundWfm, -1800, 0, 35, 35}, {"60 lines USB, AM sound", 60, kNbtvUsb, kNbtvSoundAm, 4000, 0, 45, 24},
        {"60 lines VSB, WFM sound", 60, kNbtvVsb, kNbtvSoundWfm, 0, 0, 35, 40}, {"60 lines FM, WFM sound", 60, kNbtvFm, kNbtvSoundWfm, 500, 0, 35, 40},
        {"60 lines AM, WFM 25 kHz higher", 60, kNbtvAm, kNbtvSoundWfm, 300, 25e3, 35, 35}, {"60 lines USB, AM 20 kHz higher", 60, kNbtvUsb, kNbtvSoundAm, 300, 20e3, 45, 20},
        {"60 lines AM, no sound", 60, kNbtvAm, kNbtvSoundOff, 300, 0, 40, 0}, {"32 lines LSB, no sound", 32, kNbtvLsb, kNbtvSoundOff, 300, 0, 40, 0}};
    for (const RxCase& k : cases) received(k);
    if (fails) { printf("%d FAILED\n", fails); return 1; }
    printf("ALL PASSED\n");
    return 0;
}
