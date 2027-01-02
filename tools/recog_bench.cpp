// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// How good is signal recognition? For every mode with a test-signal generator: its signal, moved by a random frequency offset, with a random
// clock error and white noise at a chosen SNR, goes through what "Identify all signals" runs (specx::proposeAll) and the answer is scored
// against the mode that made it. docs/RECOGNITION.md has the results and says how to read them.
//
//   recog_bench [--mode a,b] [--shard i/n] [--snr 20,10,5] [--seconds S] [--seed N] [--trials N] [--rf] [--band] [--replace-noise]
//               [--skip S] [--features f.csv]
//               [--noise N] [--out cases.csv]        one CSV line per case (stdout, or the file), then the summary of this run
//   recog_bench --iq f.cs8 --rate R [--centre Hz] [--at S]    what is named in a recording (interleaved signed 8 bit), S seconds into it
//   recog_bench --summarise a.csv b.csv ...          one summary (Markdown) of the CSV files of several shards
//   recog_bench --list                               every mode: its rate, and which layer of the signature table can name it
//
//   --seconds 0 (default): the app's own rule, sigid::captureSeconds(), at most 3 M samples
//   --rf             the frequency is known (the mode's usual one); without it only the samples count
//   --band           skip the search for signals: the identifier is told the signal's true band (what naming alone can do)
//   --replace-noise  the mode's signal is replaced by white noise of the same power (nothing may be reported right)
//   --skip S         the capture starts S seconds later in the generator's signal: other data, other bursts
//   --field          every case goes through what a real receiver adds, drawn from the seed: struct Field below
//   --without a,b    with --field: leave out fading, neighbour, slope or radio (which condition costs what)
//   --features F     also write what was measured on every region of the signal (sigid::featureVector), for tools/fit_likeness.py
//   --vary S         every case is another station: the generator's own settings, deviation, filters, gaps between bursts, speech, the start and end of an
//                    over, length, level and the way the region was marked are drawn from (S, mode, trial); see struct Vary. --trials N: N settings
//   --noise N        N more captures of nothing but noise, at 48 kHz, 250 kHz, 2.4 MHz and 10 MHz in turn
//
// SNR: the power of the signal while it is on, over the noise in the width it occupies. Both come from the clean signal's own spectrum here,
// not from the identifier. The same seed gives the same cases whatever the shard, and the same draws at every SNR; only `ms` differs.
#include "../tests/common/impair.h"
#include "dect2/common/stable_random.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/sig_ident.h"
#include "dect2/source/source.h"
#include "dect2/specx/scan_propose.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;

// Some generators read the wall clock (FM and DAB send the time, FT8 and JS8 wait for their time slot), so the same seed gave another signal a
// minute later. In this program it is always 2 s past noon, 1 January 2026 UTC. The timeouts use the steady clock, which still runs.
#ifndef _WIN32
constexpr long long kPinnedUnix = 1767268802;
std::chrono::system_clock::time_point std::chrono::system_clock::now() noexcept { return time_point(std::chrono::seconds(kPinnedUnix)); }
#ifndef __THROW
#define __THROW   // glibc declares time() noexcept, others do not
#endif
extern "C" time_t time(time_t* t) __THROW { if (t) *t = (time_t)kPinnedUnix; return (time_t)kPinnedUnix; }
#endif

namespace {

double gSkip = 0;   // --skip

struct Mode {
    std::string label, modeId, subId;   // the truth: ModeTuning::id and SubMode::id ("" none)
    int std = 0;                        // engine standard; 0 DVB-T2, -1 DVB-T, -2 ATSC (they come through the synthetic source)
    const SubMode* sub = nullptr;
    double rate = 0, mhz = 0;
};

// The same modes at the same rates as tests/specx/test_specx_idmatrix.cpp, so the figures compare
std::vector<Mode> allModes() {
    std::vector<Mode> v = {{"dvbt2", "dvbt", "", 0, nullptr, 10e6, 522},      {"dvbt", "dvbt", "", -1, nullptr, 10e6, 522},
                           {"atsc", "atsc", "", -2, nullptr, 10e6, 575},      {"dab", "dab", "", 4, nullptr, 2.048e6, 227.36},
                           {"atsc3", "atsc3", "", 5, nullptr, 8e6, 575},      {"isdbt", "isdbt", "", 6, nullptr, 8e6, 557},
                           {"fm", "fm", "", 7, nullptr, 1e6, 98.5}};
    int nsub = 0;
    const SubMode* subs = subModes(nsub);
    std::set<int> hasSub;
    for (int i = 0; i < nsub; i++) hasSub.insert(subs[i].stdMode);
    for (int s = 8; s < 200; s++) {
        const ModeTuning* mt = modeTuning(s);
        if (!mt || hasSub.count(s)) continue;
        double rate = std::max(mt->sampleRate, mt->minSampleRate);
        if (rate > 12e6 && mt->minSampleRate <= 12e6) rate = std::max(mt->minSampleRate, 10e6);
        v.push_back({mt->id, mt->id, "", s, nullptr, rate, mt->defMhz});
    }
    for (int i = 0; i < nsub; i++) {
        const ModeTuning* mt = modeTuning(subs[i].stdMode);
        if (!mt) continue;
        const double rate = std::max(mt->sampleRate, mt->minSampleRate);
        v.push_back({subs[i].id, mt->id, subs[i].id, subs[i].stdMode, &subs[i], rate > 12e6 ? 10e6 : rate, subs[i].defMhz});
    }
    return v;
}

// Test signals with nothing in them for a spectrum to recognise: listed as skipped, never counted
const char* skipReason(const std::string& label) {
    if (label == "gnss" || label == "astro") return "below the noise floor by design";
    if (label == "specx" || label == "specan") return "a spectrum tool, not a signal";
    return nullptr;
}

// The best layer of the signature table that has the mode: 0 hand-written, 1 measured, 2 name and frequency only, 3 not there
int tableLayer(const Mode& m) {
    int best = 3;
    for (size_t i = 0; i < sigid::signatureCount(); i++) {
        const sigid::SigInfo& s = sigid::signatureInfo(i);
        if (m.modeId == s.modeId && (m.subId.empty() || m.subId == s.subId)) best = std::min(best, s.source);
    }
    return best;
}
const char* const kLayer[] = {"hand-written", "measured", "name only", "missing"};

bool render(Mode& m, double seconds, std::vector<cf32>& out, std::string& why, const std::function<void(SynthConfig&)>& settings = nullptr) {
    auto samples = [&](double rate) { return seconds > 0 ? (size_t)(rate * seconds) : (size_t)std::min(rate * sigid::captureSeconds(rate), 3.0e6); };
    std::vector<cf32> all;
    size_t skip = 0;
    if (m.std <= 0) {
        TuneSettings t;
        t.centerHz = m.mhz * 1e6; t.sampleRate = m.rate; t.bandwidthMhz = m.std == -2 ? 6 : 8;
        t.synth.snrDb = 60; t.synth.pace = 40; t.synth.atsc = m.std == -2; t.synth.dvbt = m.std == -1;
        if (settings) settings(t.synth);
        IqRing ring(1u << 24);
        auto src = makeSource(DeviceInfo());
        if (!src->start(t, ring, why)) return false;
        if (src->sampleRate() > 0) m.rate = src->sampleRate();
        skip = (size_t)(m.rate * (0.1 + gSkip));
        all.resize(skip + samples(m.rate));
        size_t got = 0;
        const auto t0 = std::chrono::steady_clock::now();
        while (got < all.size() && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(120)) {
            const size_t k = ring.read(all.data() + got, all.size() - got);
            got += k;
            if (!k) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        src->stop();
        if (got < all.size()) { why = "source too slow"; return false; }
    } else {
        SynthConfig sc;
        sc.snrDb = 60; sc.mode = m.std; sc.dab = m.std == 4;
        if (m.sub) applySubModeSynth(sc, *m.sub);
        if (settings) settings(sc);
        auto g = makeModeSynth(m.std, sc, m.rate);
        if (!g) { why = "no generator"; return false; }
        skip = (size_t)(m.rate * (0.1 + gSkip));
        all.resize(skip + samples(m.rate));
        g->generate(all.data(), all.size());
    }
    out.assign(all.begin() + (ptrdiff_t)skip, all.end());
    return true;
}

// What the clean signal is, measured without the identifier
constexpr double kMinWidthHz = 100;   // a bare carrier has no width of its own: its SNR is given in 100 Hz
struct Truth { double lo = 0, hi = 0, width = 0, onPower = 0, duty = 1, peak = 0; };   // 99 % band, the width occupied inside it (gaps between channels left out)
Truth measureAt(const std::vector<cf32>& x, double fs, int N) {
    Truth t;
    if (x.size() < (size_t)N) return t;
    Fft fft(N);
    std::vector<cf32> b(N);
    std::vector<double> p(N, 0.0);
    for (size_t at = 0; at + N <= x.size(); at += N) {
        for (int i = 0; i < N; i++) { const float w = 0.5f - 0.5f * std::cos(6.2831853f * i / N); b[i] = x[at + i] * w * w; }
        fft.forward(b.data());
        for (int i = 0; i < N; i++) p[(i + N / 2) % N] += std::norm(b[i]);
    }
    std::vector<double> s = p;
    std::nth_element(s.begin(), s.begin() + N / 20, s.end());
    const double floor = s[N / 20], peak = *std::max_element(p.begin(), p.end());
    double tot = 0, c = 0;
    for (double& v : p) { v = std::max(0.0, v - floor); tot += v; }
    if (tot <= 0) return t;
    int lo = -1, hi = N - 1;
    for (int i = 0; i < N; i++) { c += p[i]; if (lo < 0 && c >= 0.005 * tot) lo = i; if (c >= 0.995 * tot) { hi = i; break; } }
    t.peak = ((double)(std::max_element(p.begin(), p.end()) - p.begin()) - N / 2) * fs / N;
    int used = 0;
    for (int i = lo; i <= hi; i++) used += p[i] > peak * 1e-4;
    const double bin = fs / N;
    t.lo = (lo - N / 2) * bin; t.hi = (hi + 1 - N / 2) * bin; t.width = std::max(used * bin, kMinWidthHz);
    const size_t blk = std::clamp((size_t)(fs * std::max(1e-4, 20 / t.width)), (size_t)16, x.size() / 20);
    std::vector<double> e;
    for (size_t at = 0; at + blk <= x.size(); at += blk) { double q = 0; for (size_t i = 0; i < blk; i++) q += std::norm(x[at + i]); e.push_back(q / blk); }
    const double top = *std::max_element(e.begin(), e.end());
    size_t on = 0;
    for (double q : e) if (q > 0.1 * top) { t.onPower += q; on++; }
    t.onPower /= on; t.duty = (double)on / e.size();
    return t;
}

// with bins fine enough for its width (at least 64 over it, while 8 stretches still average)
Truth measure(const std::vector<cf32>& x, double fs) {
    int N = 8192;
    Truth t = measureAt(x, fs, N);
    while (t.width < 64 * fs / N && x.size() >= (size_t)N * 16) t = measureAt(x, fs, N *= 2);
    return t;
}

struct Rng {
    std::mt19937 g;
    explicit Rng(uint32_t s) : g(s) {}
    double u(double a, double b) { return dect2::uniform_real_distribution<double>(a, b)(g); }
};
void addNoise(std::vector<cf32>& x, double power, Rng& r) {
    dect2::normal_distribution<double> d(0, std::sqrt(power / 2));
    for (cf32& v : x) { const double a = d(r.g), b = d(r.g); v += cf32((float)a, (float)b); }
}
// --field: the conditions of a real antenna and radio, all drawn from the case's seed. Another place in the generator's message (so also the middle
// of a burst), a clock up to 50 ppm off, two or three paths that fade as they do in that band, the level drifting by up to 3 dB each way, a
// neighbour 25 dB stronger two channel widths away (when the capture has the room), a sloping passband, and after the noise the IQ image and
// the DC spike 35 dB down and the 8 bits of the converter.
struct Field {
    Rng r;
    explicit Field(uint32_t seed) : r(seed ^ 0x5bd1e995u) {}
    void channel(std::vector<cf32>& x, double fs, double mhz) {
        const double spread = mhz < 30 ? 1.5e-3 : mhz < 1000 ? 4e-6 : 0.4e-6, doppler = mhz < 30 ? 0.5 : mhz < 1000 ? 8 : 25;
        const int paths = r.u(0, 1) < 0.5 ? 2 : 3;
        struct Path { size_t delay; double gain, steady, f[6], ph[6]; } p[3];
        for (int k = 0; k < paths; k++) {
            p[k].delay = k ? (size_t)(r.u(0.1, 1) * spread * fs + 0.5) : 0;
            p[k].gain = k ? std::pow(10.0, r.u(-15, -4) / 20) : 1;
            p[k].steady = k ? 0 : 0.85;   // the first path mostly stands still, the echoes fade fully
            for (int i = 0; i < 6; i++) { p[k].f[i] = doppler * std::cos(r.u(0, 6.2831853)); p[k].ph[i] = r.u(0, 6.2831853); }
        }
        const double drift = r.u(-3, 3), dur = (double)x.size();
        const std::vector<cf32> in = x;
        constexpr size_t B = 64;       // the gains, renewed every 64 samples and on a straight line between
        auto gain = [&](const Path& q, double n) {
            std::complex<double> g(q.steady, 0);
            const double a = std::sqrt((1 - q.steady * q.steady) / 6);
            for (int i = 0; i < 6; i++) g += std::polar(a, 6.2831853 * q.f[i] * n / fs + q.ph[i]);
            return g * q.gain * std::pow(10.0, drift * (2 * n / dur - 1) / 20);
        };
        double before = 0, after = 0;
        for (const cf32& v : in) before += std::norm(v);
        std::fill(x.begin(), x.end(), cf32(0, 0));
        for (int k = 0; k < paths; k++)
            for (size_t at = 0; at < x.size(); at += B) {
                const cf32 g0(gain(p[k], (double)at)), dg = (cf32(gain(p[k], (double)(at + B))) - g0) / (float)B;
                for (size_t i = std::max(at, p[k].delay); i < std::min(at + B, x.size()); i++) {
                    const cf32 g = g0 + dg * (float)(i - at), v = in[i - p[k].delay];
                    x[i] += cf32(g.real() * v.real() - g.imag() * v.imag(), g.real() * v.imag() + g.imag() * v.real());
                }
            }
        for (const cf32& v : x) after += std::norm(v);
        const float s = after > 0 ? (float)std::sqrt(before / after) : 1.f;
        for (cf32& v : x) v *= s;
    }
    void neighbour(std::vector<cf32>& x, double fs, double lo, double hi, double power) {
        const double w = std::max(hi - lo, 500.0), lim = 0.48 * fs - 0.5 * w, mid = 0.5 * (lo + hi);
        double at = mid + (r.u(0, 1) < 0.5 ? -2 : 2) * w;
        if (std::fabs(at) > lim) at = 2 * mid - at;
        if (std::fabs(at) > lim) return;
        const float a = (float)(1 - std::exp(-6.2831853 * 0.25 * w / fs));
        std::vector<cf32> n(x.size(), cf32(0, 0));
        addNoise(n, 1, r);
        cf32 z[8] = {};
        double p = 0;
        for (cf32& v : n) { for (cf32& q : z) { q += a * (v - q); v = q; } p += std::norm(v); }
        const float g = (float)std::sqrt(power * std::pow(10.0, 2.5) / (p / (double)n.size()));
        impair::shift(n, at, fs);
        for (size_t i = 0; i < x.size(); i++) x[i] += g * n[i];
    }
    void slope(std::vector<cf32>& x) {     // up to 1.5 dB each way from one edge of the passband to the other
        const cf32 a = std::polar((float)r.u(0, 0.17), (float)(r.u(0, 1) < 0.5 ? 1.5707963 : -1.5707963));
        cf32 last(0, 0);
        for (cf32& v : x) { const cf32 in = v; v += a * last; last = in; }
    }
    void radio(std::vector<cf32>& x, bool noClip = false) {
        double p = 0;
        float peak = 1e-20f;
        for (const cf32& v : x) { p += std::norm(v); peak = std::max({peak, std::fabs(v.real()), std::fabs(v.imag())}); }
        const float rms = (float)std::sqrt(p / (double)std::max<size_t>(1, x.size())), down = 0.01778f;
        float full = 127 * (float)r.u(0.1, 0.3) / std::max(rms, 1e-20f);
        if (noClip) full = std::min(full, 120 / peak);
        const cf32 image = std::polar(down, (float)r.u(0, 6.28)), dc = std::polar(down * rms, (float)r.u(0, 6.28));
        auto bits = [](float v) { return std::clamp(std::round(v), -128.f, 127.f) / 128; };
        for (cf32& v : x) { const cf32 y = (v + image * std::conj(v) + dc) * full; v = cf32(bits(y.real()), bits(y.imag())); }
    }
};
// --vary: another station of the same mode. The generators make one well-behaved transmitter each; the settings of a mode that are free on the air, and
// what differs from one transmitter and one listener to the next, are drawn here. Everything comes from the case's own seed (--vary, mode, setting).
bool in(const std::string& label, const char* list) { return (" " + std::string(list) + " ").find(" " + label + " ") != std::string::npos; }
struct Vary {
    Rng r;
    enum Look { Marked, Clicked, Searched } look = Searched;   // the region: given, from a click and up to 10 % wrong, or found by the search
    double levelDb = 0;
    bool speech = false, ownDeviation = false;
    double depth = 0;
    std::string drawn;                                         // for the messages
    explicit Vary(uint32_t seed) : r(seed ^ 0x9e3779b9u) {}
    int pick(int lo, int hi) { return std::min(hi, (int)std::floor(r.u(lo, hi + 1))); }
    int of(std::initializer_list<int> v) { return v.begin()[pick(0, (int)v.size() - 1)]; }
    double about(double v) { return v * r.u(0.9, 1.1); }

    // the options of the generators (every mode's <mode>_gen.h says what they mean); never one that makes it another entry of the mode list
    void settings(const std::string& m, SynthConfig& c) {
        int* o = c.modeOpt;
        double* v = c.modeVal;
        const auto was = std::vector<int>(o, o + 12);
        if (m == "pocsag") { o[2] = pick(1, 3); o[4] = (int)about(4500); ownDeviation = true; }
        else if (m == "flex") { o[2] = pick(4, 7); o[4] = (int)about(4800); ownDeviation = true; }
        else if (m == "lbj") { o[4] = (int)about(4200); ownDeviation = true; }
        else if (m == "rtty") { o[1] = pick(0, 3); o[2] = pick(0, 4); }
        else if (m == "dmr") { o[0] = pick(1, 15); o[2] = pick(0, 1); o[3] = pick(0, 2); o[4] = pick(1, 9999); }
        else if (in(m, "nxdn p25 m17 vdes gsmr cell nbiot packet")) o[0] = pick(0, 2);
        else if (m == "drm") o[0] = pick(1, 4);
        else if (m == "dvbs") { o[0] = pick(0, 1); o[1] = pick(0, 3); o[3] = pick(0, 5); }
        else if (m == "dvbc") { o[0] = pick(0, 4); v[0] = 1e3 * of({6952, 6900, 6900, 6875, 6111}); }
        else if (m == "dvbt") { c.dvbtMode = pick(0, 1); c.dvbtGuard = pick(0, 3); c.dvbtMod = pick(0, 2); }
        else if (m == "isdbt") { c.isdbtMode = pick(1, 3); c.isdbtGuard = pick(0, 3); c.isdbtMod = pick(1, 3); }
        else if (m == "atsc3") { o[0] = pick(0, 3); o[3] = pick(1, 7); }
        else if (m == "hdr") { o[0] = of({0, 2, 4}); v[0] = r.u(-3, 3); }
        else if (in(m, "meteor hrpt")) o[0] = pick(1, 3);
        else if (m == "elektro") o[0] = of({0, 1, 2, 3, 5, 6});
        else if (m == "horus") o[0] = pick(0, 4);
        else if (m == "freedv") o[1] = pick(0, 2);
        else if (m == "hamdrm") { o[1] = pick(1, 3); o[2] = pick(0, 1); o[3] = pick(1, 3); }
        else if (in(m, "olivia contestia")) {   // the pairs in use: 4/250 8/250 8/500 16/500 16/1000 32/1000 64/2000
            static const int kPairs[][2] = {{2, 2}, {3, 2}, {3, 3}, {4, 3}, {4, 4}, {5, 4}, {6, 5}};
            const int* p = kPairs[pick(0, 6)];
            o[1] = p[0]; o[2] = p[1];
        } else if (m == "mfsk") o[1] = pick(1, 8);
        else if (in(m, "thor dominoex")) o[1] = pick(1, 6);
        else if (m == "hell") o[1] = pick(1, 7);
        else if (m == "wefax") { o[3] = of({0, 0, 60, 90}); o[4] = of({0, 288}); }
        else if (m == "acars") { o[0] = pick(3, 12); o[1] = pick(1, 9999); o[2] = pick(60, 95); o[3] = pick(0, 2); }
        else if (m == "ais") { o[0] = pick(5, 30); o[1] = pick(1, 9999); }
        else if (in(m, "vdl2 hfdl")) { o[0] = pick(3, 20); o[1] = pick(1, 9999); }
        else if (m == "iridium") { o[0] = pick(1, 4); o[1] = pick(1, 9999); }
        else if (in(m, "am simplexfm twowayfm")) {
            speech = r.u(0, 1) < 0.75;
            depth = m == "am" ? r.u(0.5, 0.95) : m == "twowayfm" ? r.u(0.3, 0.55) : r.u(0.4, 1);   // of the carrier, or of 5 kHz
            v[1] = r.u(300, 2500);
            v[2] = speech ? 1e-9 : depth;      // the bare carrier: talk() modulates it
        }
        char b[64];
        for (int i = 0; i < 12; i++) if (o[i] != was[(size_t)i]) { snprintf(b, sizeof b, " o%d=%d", i, o[i]); drawn += b; }
        for (int i = 0; i < 3; i++) if (v[i] != 0) { snprintf(b, sizeof b, " v%d=%g", i, v[i]); drawn += b; }
    }

    // something like a voice: syllables of a buzzing (or, for a quarter, hissing) source through three resonances, with pauses. 48 kHz, peak 1
    std::vector<float> voice(size_t n) {
        std::vector<float> a(n);
        const double fs = 48e3, pitch = r.u(90, 220);
        double y[3][2] = {}, ph = 0, power = 1e-18;
        for (size_t at = 0; at < n;) {
            const size_t len = (size_t)(fs * r.u(0.08, 0.3));
            const bool pause = r.u(0, 1) < 0.22, hiss = r.u(0, 1) < 0.25;
            const double f[3] = {r.u(300, 850), r.u(900, 2200), r.u(2300, 2900)}, g[3] = {1, r.u(0.3, 0.8), r.u(0.1, 0.5)}, loud = pause ? 0 : r.u(0.3, 1), bend = r.u(-0.15, 0.15);
            for (size_t i = 0; i < len && at < n; i++, at++) {
                const double u = (double)i / (double)len, e = loud * std::sin(3.14159265 * u);
                ph += pitch * (1 + bend * u) / fs;
                double src = 0.02 * r.u(-1, 1), out = 0;
                if (ph >= 1) { ph -= 1; src += hiss ? 0 : 1; }
                if (hiss) src += 0.2 * r.u(-1, 1);
                for (int k = 0; k < 3; k++) {
                    const double q = std::exp(-3.14159265 * 90 * (k + 1) / fs), w = 2 * q * std::cos(6.2831853 * f[k] / fs) * y[k][0] - q * q * y[k][1] + src * e * (1 - q) * 8;
                    y[k][1] = y[k][0]; y[k][0] = w; out += g[k] * w;
                }
                a[at] = (float)out;
                power += out * out;
            }
        }
        const float g = (float)(0.4 / std::sqrt(power / (double)std::max<size_t>(1, n)));      // levelled, as transmitters do
        for (float& v : a) v = std::tanh(v * g);
        return a;
    }
    void talk(std::vector<cf32>& x, double fs, const std::string& m) {
        const std::vector<float> a = voice((size_t)((double)x.size() / fs * 48e3) + 3);
        const double sub = m == "twowayfm" && r.u(0, 1) < 0.5 ? r.u(67, 250) : 0;   // the tone below the voice that opens the other radio
        double ph = 0;
        for (size_t i = 0; i < x.size(); i++) {
            const double t = (double)i / fs * 48e3;
            const size_t k = (size_t)t;
            double s = a[k] + (a[k + 1] - a[k]) * (t - (double)k);
            if (m == "am") { x[i] *= (float)(1 + depth * s); continue; }
            if (sub > 0) s = 0.85 * s + 0.15 * std::sin(6.2831853 * sub * (double)i / fs);
            ph = std::remainder(ph + 6.2831853 * depth * 5000 * s / fs, 6.2831853);
            x[i] *= cf32((float)std::cos(ph), (float)std::sin(ph));
        }
    }

    // on the air or not, in blocks fine enough for the signal's width
    static std::vector<char> onAir(const std::vector<cf32>& x, double fs, double width, size_t& blk) {
        blk = std::clamp((size_t)(fs * std::max(2e-5, 8 / width)), (size_t)16, std::max<size_t>(16, x.size() / 50));
        std::vector<double> e;
        for (size_t at = 0; at + blk <= x.size(); at += blk) { double q = 0; for (size_t i = 0; i < blk; i++) q += std::norm(x[at + i]); e.push_back(q); }
        std::vector<char> on(e.size());
        if (e.empty()) return on;
        const double top = *std::max_element(e.begin(), e.end());
        for (size_t i = 0; i < e.size(); i++) on[i] = e[i] > 0.05 * top;
        return on;
    }
    // f(first, last) for every stretch with that state, in samples
    template <class F> static void stretches(const std::vector<char>& on, size_t blk, size_t n, char state, F f) {
        for (size_t i = 0; i < on.size();) {
            size_t j = i;
            while (j < on.size() && on[j] == on[i]) j++;
            if (on[i] == state) f(i * blk, j == on.size() ? n : j * blk);
            i = j;
        }
    }

    // the deviation up to 8 % off, burst by burst around its own middle; only where one transmitter at a time has a constant envelope
    void deviation(std::vector<cf32>& x, double fs, const Truth& t) {
        const float by = (float)r.u(0.92, 1.08);
        size_t blk = 0;
        const std::vector<char> on = onAir(x, fs, t.width, blk);
        double a = 0, b = 0, k = 0;
        for (size_t i = 1; i + 1 < on.size(); i++) if (on[i - 1] && on[i] && on[i + 1])
            for (size_t j = i * blk; j < (i + 1) * blk; j++) { const double p = std::norm(x[j]); a += std::sqrt(p); b += p; k++; }
        if (k < 1 || b <= 0 || b / k / ((a / k) * (a / k)) > 1.006) return;       // the envelope moves by more than 8 %
        stretches(on, blk, x.size(), 1, [&](size_t from, size_t to) {
            double s = 0, w = 0;
            for (size_t i = from + 1; i < to; i++) { const cf32 d = x[i] * std::conj(x[i - 1]); const double p = std::abs(d); s += p * std::arg(d); w += p; }
            const double mid = w > 0 ? s / w : 0;
            double ph = std::arg(x[from]);
            cf32 last = x[from];
            for (size_t i = from + 1; i < to; i++) {
                ph = std::remainder(ph + mid + by * (std::arg(x[i] * std::conj(last)) - mid), 6.2831853071795865);
                last = x[i];
                x[i] = std::polar(std::abs(last), (float)ph);
            }
        });
    }
    // another transmit filter: up to 1.5 dB of tilt over the band, up to 3 dB down at its edges and falling on outside
    void filter(std::vector<cf32>& x, double fs, const Truth& t) {
        const double tilt = r.u(-1.5, 1.5), edge = r.u(0, 3), flat = r.u(0.6, 0.9), half = 0.5 * std::max(t.hi - t.lo, 200.0), mid = 0.5 * (t.lo + t.hi);
        int N = 1024;
        while ((size_t)N < x.size()) N *= 2;
        std::vector<cf32> b(x);
        b.resize((size_t)N);
        Fft fft(N);
        fft.forward(b.data());
        for (int i = 0; i < N; i++) {
            const double u = ((i < N / 2 ? i : i - N) * fs / N - mid) / half, a = std::fabs(u);
            b[(size_t)i] *= (float)std::pow(10.0, (tilt * std::clamp(u, -1.0, 1.0) / 2 - std::min(40.0, edge * std::max(0.0, (a - flat) / (1 - flat)))) / 20) / (float)N;
        }
        fft.inverse(b.data());
        std::copy(b.begin(), b.begin() + (ptrdiff_t)x.size(), x.begin());
    }
    // longer pauses between the bursts: each gap played up to three times over
    void gaps(std::vector<cf32>& x, double fs, const Truth& t) {
        const double by = r.u(0, 2);
        size_t blk = 0;
        const std::vector<char> on = onAir(x, fs, t.width, blk);
        const size_t least = (size_t)(fs * std::max(1e-4, 60 / t.width));
        std::vector<cf32> out;
        size_t done = 0;
        stretches(on, blk, x.size(), 0, [&](size_t from, size_t to) {
            if (to - from < least || from == 0 || to == x.size()) return;
            out.insert(out.end(), x.begin() + (ptrdiff_t)done, x.begin() + (ptrdiff_t)to);
            done = to;
            const size_t a = from + blk, b = to - blk;                  // clear of both bursts
            size_t more = (size_t)(by * r.u(0.8, 1.2) * (double)(to - from));
            more = std::min(more, x.size() * 2 - std::min(x.size() * 2, out.size()));
            for (size_t i = 0; b > a && i < more; i++) out.push_back(x[a + i % (b - a)]);
        });
        if (!done) return;
        out.insert(out.end(), x.begin() + (ptrdiff_t)done, x.end());
        x = std::move(out);
    }
    // 60 to 100 % of the usual capture, from a place that has a fair part of the signal's bursts
    void cut(std::vector<cf32>& x, size_t usual, double fs, const Truth& t) {
        const size_t n = std::min(x.size(), (size_t)((double)usual * r.u(0.6, 1)));
        size_t blk = 0;
        const std::vector<char> on = onAir(x, fs, t.width, blk);
        const double all = (double)std::count(on.begin(), on.end(), 1) / (double)std::max<size_t>(1, on.size());
        size_t best = 0;
        double most = -1;
        for (int i = 0; i < 8 && most < 0.5 * all; i++) {
            const size_t at = (size_t)(r.u(0, 1) * (double)(x.size() - n)), a = at / blk, b = std::min(on.size(), (at + n) / blk);
            const double have = b > a ? (double)std::count(on.begin() + (ptrdiff_t)a, on.begin() + (ptrdiff_t)b, 1) / (double)(b - a) : 0;
            if (have > most) { most = have; best = at; }
        }
        x.erase(x.begin(), x.begin() + (ptrdiff_t)best);
        x.resize(n);
    }
    // the key pressed after the capture began, or let go before it ends
    void key(std::vector<cf32>& x, double fs) {
        const bool late = r.u(0, 1) < 0.5;
        const size_t n = x.size(), at = (size_t)((double)n * (late ? r.u(0.1, 0.5) : r.u(0.5, 0.9))), ramp = std::max<size_t>(1, (size_t)(0.001 * fs));
        for (size_t i = 0; i < n; i++) {
            const double in = (late ? (double)i - (double)at : (double)at - (double)i) / (double)ramp;
            x[i] *= (float)std::clamp(in, 1e-3, 1.0);
        }
    }

    // the whole clean signal of a case; false: there is none. Drawn again, up to four times, when the capture caught only the generator's own noise
    // floor (between two bursts) or a bare line (a preamble): neither shows the mode. The modes that are nothing else keep the last draw
    bool make(Mode& m, double seconds, std::vector<cf32>& x, Truth& t, std::string& why) {
        for (int i = 0;; i++) {
            drawn.clear(); speech = ownDeviation = false;
            if (!once(m, seconds, x, t, why)) { if (i == 3) return false; continue; }
            const char* poor = t.hi - t.lo > 0.87 * m.rate ? "noise only" : t.width <= kMinWidthHz ? "a line only" : nullptr;
            if (!poor || i == 3) return true;
            fprintf(stderr, "again %s:%s: %s\n", m.label.c_str(), drawn.c_str(), poor);
        }
    }
    bool once(Mode& m, double seconds, std::vector<cf32>& x, Truth& t, std::string& why) {
        const std::string& l = m.label;
        const double keep = gSkip;
        gSkip = keep + r.u(0, 1);
        const bool ok = render(m, seconds, x, why, [&](SynthConfig& c) { settings(l, c); });
        gSkip = keep;
        if (!ok) return false;
        const size_t usual = x.size();
        if (speech) talk(x, m.rate, l);
        t = measure(x, m.rate);
        if (t.onPower <= 1e-12) { why = "its test signal is silent in this capture"; return false; }
        // not where the tones or chirps are exact by design, nor phase keying with a constant envelope, nor our own modes
        if (!ownDeviation && !in(m.modeId, "hfdig mesh marine xlinknb rclink vorils loraraw iono js8 fsq ifkp ale mt63 sitor dgps eloran time hfbeacon ardop milhf zigbee "
                                           "uplink gnss sbas astro codar psk kaal kavb kapp kaft kait kaws")) {
            std::vector<cf32> other = x;
            deviation(other, m.rate, t);
            const Truth o = measure(other, m.rate);
            if (o.hi - o.lo < 1.3 * (t.hi - t.lo)) x = std::move(other);    // else weaker signals beside a strong one: they would smear
        }
        filter(x, m.rate, t);
        if (in(l, "packet acars vdl2 hfdl adsb modeac flarm wmbus zwave zigbee meshtastic meshcore loraaprs meshcom lorawan reticulum loraraw sigfox mioty argos sarsat wisun "
                  "wifi halow ble bletracker ant rid cubesat pocsag multitone lbj klw sitor dsc navtex goesdcs wfbng mavlink ardop winmor same milhf ale mscatter dme"))
            gaps(x, m.rate, t);
        cut(x, usual, m.rate, t);
        if (in(l, "dmr nxdn p25 m17 dstar fusion dpmr simplexfm twowayfm airband freedv ltr") && r.u(0, 1) < 1.0 / 3) key(x, m.rate);
        const double before = t.width;
        t = measure(x, m.rate);
        if (t.onPower <= 1e-12) { why = "silent after the changes"; return false; }
        // the filter took the generator's noise floor down outside the band only, so inside it now counts as signal; a voice fills its band, beside a strong carrier
        t.width = speech ? std::max(t.hi - t.lo, kMinWidthHz) : std::min(t.width, before);
        const double how = r.u(0, 3);
        look = how < 1 ? Marked : how < 2 ? Clicked : Searched;
        levelDb = -r.u(1, 40);
        return true;
    }
    // half of the cases without --field: one weak echo that stands still
    void echo(std::vector<cf32>& x, double fs, double mhz) {
        const bool with = r.u(0, 1) < 0.5;
        const size_t d = (size_t)(r.u(0.1, 1) * (mhz < 30 ? 1e-3 : mhz < 1000 ? 3e-6 : 0.3e-6) * fs + 0.5);
        const cf32 g = std::polar((float)std::pow(10.0, r.u(-20, -8) / 20), (float)r.u(0, 6.2831853));
        if (with) for (size_t i = x.size(); i-- > d;) x[i] += g * x[i - d];
    }
    std::vector<specx::Proposal> identify(const std::vector<cf32>& x, double fs, const Truth& t, double offset, double centre, double wrongLo, double wrongHi, bool unknown) const {
        double lo = t.lo + offset, hi = t.hi + offset;
        if (look == Searched) { specx::ScanOptions so; so.rfHz = centre; so.keepUnknown |= unknown; return specx::proposeAll(x.data(), x.size(), fs, so); }
        if (look == Clicked) {
            const sigid::Region at = sigid::regionAt(x.data(), x.size(), fs, t.peak + offset, t.width);
            const double w = at.hiHz - at.loHz;
            lo = at.loHz + wrongLo * w; hi = at.hiHz + wrongHi * w;
        }
        return {specx::proposeOne(x.data(), x.size(), fs, lo, hi, centre)};
    }
    // nothing broken goes into a fit
    static const char* fault(const std::vector<cf32>& x) {
        float peak = 0;
        size_t full = 0;
        for (const cf32& v : x) {
            if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) return "not finite";
            const float a = std::max(std::fabs(v.real()), std::fabs(v.imag()));
            peak = std::max(peak, a); full += a >= 0.99f;
        }
        return peak <= 0 ? "silent" : full ? "clipped" : nullptr;
    }
};
uint32_t caseSeed(uint32_t seed, const std::string& label, int trial) {
    uint32_t h = 2166136261u ^ seed;
    for (char c : label) h = (h ^ (uint8_t)c) * 16777619u;
    return (h ^ (uint32_t)trial) * 16777619u;
}

// One line of the CSV. outcome: right, top3 (not first, but in the first three), wrong, wrong_sure (shown as "Sure:"), nothing, noise_ok, noise_named
struct Row {
    std::string label; double snr = 0; int trial = 0;
    std::string outcome, named, namedMode, sureness;
    double confidence = 0; int in3 = 0, sameMode = 0, pieces = 0;
    double widthHz = 0, duty = 0, offsetHz = 0, ppm = 0, foundSnr = 0, foundWidthHz = 0;
    std::string measured; double ms = 0;
};
const char* const kHeader = "mode,snr_db,trial,outcome,named,named_mode,sureness,confidence,truth_in_first_3,right_mode_any_variant,pieces,"
                            "width_hz,duty,offset_hz,clock_ppm,found_snr_db,found_width_hz,measured,ms";
std::string clean(std::string s) { for (char& c : s) if (c == ',' || c == '"' || c == '\n') c = ';'; return s; }
void print(FILE* f, const Row& r) {
    fprintf(f, "%s,%g,%d,%s,%s,%s,%s,%.3f,%d,%d,%d,%.1f,%.3f,%.1f,%.2f,%.1f,%.1f,%s,%.0f\n", r.label.c_str(), r.snr, r.trial, r.outcome.c_str(), clean(r.named).c_str(),
            r.namedMode.c_str(), r.sureness.c_str(), r.confidence, r.in3, r.sameMode, r.pieces, r.widthHz, r.duty, r.offsetHz, r.ppm, r.foundSnr, r.foundWidthHz,
            clean(r.measured).c_str(), r.ms);
    fflush(f);
}
bool parse(const std::string& line, Row& r) {
    std::vector<std::string> c(1);
    for (char ch : line) { if (ch == ',') c.emplace_back(); else if (ch != '\n') c.back() += ch; }
    if (c.size() != 19 || c[0] == "mode") return false;
    r.label = c[0]; r.snr = atof(c[1].c_str()); r.trial = atoi(c[2].c_str()); r.outcome = c[3]; r.named = c[4]; r.namedMode = c[5]; r.sureness = c[6];
    r.confidence = atof(c[7].c_str()); r.in3 = atoi(c[8].c_str()); r.sameMode = atoi(c[9].c_str()); r.pieces = atoi(c[10].c_str());
    r.widthHz = atof(c[11].c_str()); r.duty = atof(c[12].c_str()); r.measured = c[17]; r.ms = atof(c[18].c_str());
    return true;
}

bool isTruth(const Mode& m, const sigid::Candidate& c) { return c.modeId == m.modeId && (m.subId.empty() || c.subId == m.subId); }

// one line per region on the signal: mode, sub-mode, SNR, how many regions, the names the identifier gave with the scores of the rules alone, the features.
// With --vary two columns before the features: s<setting> and f1 under field conditions, f0 without
void printFeatures(FILE* f, const Mode& m, double snr, const std::vector<specx::Proposal>& ps, double rf, double lo, double hi, int setting, bool field) {
    std::vector<const specx::Proposal*> on;
    for (const specx::Proposal& p : ps) if (p.rfHz - rf + 0.5 * p.bwHz >= lo && p.rfHz - rf - 0.5 * p.bwHz <= hi) on.push_back(&p);
    for (const specx::Proposal* p : on) {
        fprintf(f, "%s,%s,%g,%d,", m.modeId.c_str(), m.subId.c_str(), snr, (int)on.size());
        for (const sigid::Candidate& c : p->result.cands) fprintf(f, "%s/%s:%.1f;", c.modeId.c_str(), c.subId.c_str(), c.score);
        if (setting >= 0) fprintf(f, ",s%d,f%d", setting, (int)field);
        for (float v : sigid::featureVector(p->result.f)) fprintf(f, ",%.5g", v);
        fprintf(f, "\n");
    }
}

void score(const Mode& m, const std::vector<specx::Proposal>& ps, double rf, double lo, double hi, Row& r) {
    const specx::Proposal* first = nullptr;   // the answer the user reads first among those that lie on the signal
    for (const specx::Proposal& p : ps) {
        const double c = p.rfHz - rf, h = 0.5 * p.bwHz;
        if (c + h < lo || c - h > hi) continue;
        r.pieces++;
        if (!first) first = &p;
    }
    r.outcome = "nothing";
    if (!first) return;
    const std::vector<sigid::Candidate>& k = first->result.cands;
    for (size_t i = 0; i < k.size() && i < 3; i++) r.in3 |= isTruth(m, k[i]);
    r.foundSnr = first->snrDb; r.foundWidthHz = first->bwHz; r.measured = first->summary; r.sureness = specx::surenessName(first->sureness);
    if (first->sureness == specx::SureNone) return;
    r.named = first->name; r.namedMode = k[0].subId.empty() ? k[0].modeId : k[0].subId; r.confidence = first->confidence;
    r.sameMode = k[0].modeId == m.modeId;
    r.outcome = isTruth(m, k[0]) ? "right" : first->sureness == specx::SureSure ? "wrong_sure" : r.in3 ? "top3" : "wrong";
}

void summarise(const std::vector<Row>& rows) {
    struct Tally { int n = 0, right = 0, top3 = 0, wrong = 0, sure = 0, nothing = 0, variant = 0, saidSure = 0; double ms = 0; };
    std::map<double, Tally, std::greater<double>> by;
    std::map<std::string, std::map<double, std::pair<int, int>, std::greater<double>>> mode;   // per SNR: right, n
    std::map<std::string, std::string> last;
    std::map<std::pair<std::string, std::string>, std::pair<int, int>> mix;   // times, of them sure
    int noise = 0, noiseNamed = 0, noiseFalse = 0, noiseSure = 0;
    for (const Row& r : rows) {
        if (r.label == "(noise)") { noise++; noiseNamed += r.pieces > 0; noiseFalse += r.outcome == "noise_named"; noiseSure += r.sureness == "sure"; continue; }
        Tally& t = by[r.snr];
        t.n++; t.ms += r.ms; t.right += r.outcome == "right"; t.top3 += r.outcome == "right" || r.in3; t.sure += r.outcome == "wrong_sure";
        t.wrong += r.outcome == "wrong" || r.outcome == "top3"; t.nothing += r.outcome == "nothing"; t.variant += r.outcome != "right" && r.sameMode;
        t.saidSure += r.sureness == "sure";
        auto& q = mode[r.label][r.snr];
        q.first += r.outcome == "right"; q.second++;
        if (r.outcome == "wrong" || r.outcome == "wrong_sure" || r.outcome == "top3") { auto& x = mix[{r.label, r.named}]; x.first++; x.second += r.outcome == "wrong_sure"; }
    }
    printf("\n| SNR | cases | right first | in the first three | wrong, not sure | wrong and \"sure\" | nothing | right mode, wrong variant | \"sure\" answers that are right | CPU ms per capture |\n|---|---|---|---|---|---|---|---|---|---|\n");
    for (auto& [snr, t] : by) {
        auto pc = [n = t.n](int k) { return 100.0 * k / n; };
        printf("| %g dB | %d | %.0f %% | %.0f %% | %.0f %% | %.0f %% | %.0f %% | %.0f %% | %d of %d | %.0f |\n", snr, t.n, pc(t.right), pc(t.top3), pc(t.wrong), pc(t.sure), pc(t.nothing),
               pc(t.variant), t.saidSure - t.sure, t.saidSure, t.ms / t.n);
    }
    if (noise) printf("\nNoise only: %d captures, %d with something listed, %d with a false name, %d with a \"sure\" one.\n", noise, noiseNamed, noiseFalse, noiseSure);
    // the weakest SNR still right: every stronger one tested must be right too
    std::map<double, std::vector<std::string>> weakest;
    for (auto& [label, m] : mode) {
        double w = 1e9;
        for (auto& [snr, q] : m) { if (q.first * 2 <= q.second) break; w = snr; }
        weakest[w].push_back(label);
    }
    printf("\n| weakest SNR still right | modes | which |\n|---|---|---|\n");
    for (auto& [w, v] : weakest) {
        if (w > 1e8) printf("| never right | %zu | ", v.size()); else printf("| %g dB | %zu | ", w, v.size());
        for (size_t i = 0; i < v.size(); i++) printf("%s%s", i ? ", " : "", v[i].c_str());
        printf(" |\n");
    }
    std::vector<std::pair<std::pair<std::string, std::string>, std::pair<int, int>>> mx(mix.begin(), mix.end());
    std::stable_sort(mx.begin(), mx.end(), [](auto& a, auto& b) { return a.second.second != b.second.second ? a.second.second > b.second.second : a.second.first > b.second.first; });
    printf("\n| mode | named as | times | of them \"sure\" |\n|---|---|---|---|\n");
    for (size_t i = 0; i < mx.size() && i < 20; i++) printf("| %s | %s | %d | %d |\n", mx[i].first.first.c_str(), mx[i].first.second.c_str(), mx[i].second.first, mx[i].second.second);
    std::map<std::string, std::set<std::string>> sink;
    for (auto& m : mx) sink[m.first.second].insert(m.first.first);
    std::vector<std::pair<size_t, std::string>> sk;
    for (auto& [n, s] : sink) sk.push_back({s.size(), n});
    std::sort(sk.rbegin(), sk.rend());
    printf("\n| wrong name given | to how many modes |\n|---|---|\n");
    for (size_t i = 0; i < sk.size() && i < 12; i++) printf("| %s | %zu |\n", sk[i].second.c_str(), sk[i].first);
    std::string name[4];
    for (const Mode& m : allModes()) { std::string& s = name[tableLayer(m)]; s += (s.empty() ? "" : ", ") + m.label; }
    printf("\nIn the table by name and usual frequency only (never named from the samples): %s\n\nNot in the table at all: %s\n", name[2].empty() ? "none" : name[2].c_str(),
           name[3].empty() ? "none" : name[3].c_str());
}

int recording(const char* path, double rate, double centre, double at) {
    FILE* f = fopen(path, "rb");
    if (!f || rate <= 0) { fprintf(stderr, "cannot read %s, or no --rate\n", path); if (f) fclose(f); return 2; }
    std::vector<int8_t> b(2 * (size_t)std::min(rate * sigid::captureSeconds(rate), 3.0e6));
    const bool there = fseeko(f, (off_t)(at * rate) * 2, SEEK_SET) == 0;
    b.resize(there ? fread(b.data(), 1, b.size(), f) & ~(size_t)1 : 0);
    fclose(f);
    std::vector<cf32> x(b.size() / 2);
    for (size_t i = 0; i < x.size(); i++) x[i] = cf32(b[2 * i] / 128.f, b[2 * i + 1] / 128.f);
    specx::ScanOptions so;
    so.rfHz = centre;
    const std::clock_t c0 = std::clock();
    const std::vector<specx::Proposal> ps = specx::proposeAll(x.data(), x.size(), rate, so);
    printf("%.2f s from %.2f s: %zu signals, %.0f ms of CPU\n", x.size() / rate, at, ps.size(), 1e3 * (double)(std::clock() - c0) / CLOCKS_PER_SEC);
    for (const specx::Proposal& p : ps)
        printf("%12.4f kHz %9.1f Hz wide %5.1f dB  %-7s %3.0f %%  %s  [%s]\n", p.rfHz / 1e3, p.bwHz, p.snrDb, specx::surenessName(p.sureness), 100 * p.confidence, p.name.c_str(), p.summary.c_str());
    if (const char* v = std::getenv("CANDS"); v && *v)      // the first names of every signal with their scores
        for (const specx::Proposal& p : ps) {
            printf("%12.4f kHz:", p.rfHz / 1e3);
            for (const sigid::Candidate& c : p.result.cands) printf(" %s/%s %.0f (%.0f %%)", c.modeId.c_str(), c.subId.c_str(), c.score, 100 * c.confidence);
            printf("\n");
        }
    return 0;
}

std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> v(1);
    for (char c : s) { if (c == ',') v.emplace_back(); else v.back() += c; }
    return v;
}

} // namespace

int main(int argc, char** argv) {
    std::set<std::string> only, without;
    std::vector<double> snrs = {20, 10, 5};
    int shard = 0, shards = 1, trials = 1, noise = 0;
    double seconds = 0;
    uint32_t seed = 1;
    bool rf = false, band = false, replace = false, field = false, vary = false;
    uint32_t varySeed = 0;
    const char* iq = nullptr;
    double iqRate = 0, iqCentre = 0, iqAt = 0;
    const char* out = nullptr;
    const char* features = nullptr;
    std::vector<Row> rows;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        const char* v = i + 1 < argc ? argv[i + 1] : nullptr;
        if (a == "--rf") rf = true;
        else if (a == "--band") band = true;
        else if (a == "--field") field = true;
        else if (a == "--replace-noise") replace = true;
        else if (a == "--list") {
            for (const Mode& m : allModes()) printf("%-14s %-10s %8.3f MHz %10.0f S/s  %s%s%s\n", m.label.c_str(), m.modeId.c_str(), m.mhz, m.rate, kLayer[tableLayer(m)],
                                                    skipReason(m.label) ? "; skipped: " : "", skipReason(m.label) ? skipReason(m.label) : "");
            return 0;
        } else if (a == "--summarise") {
            for (i++; i < argc; i++) {
                FILE* f = fopen(argv[i], "r");
                if (!f) { fprintf(stderr, "cannot read %s\n", argv[i]); return 2; }
                char b[2048];
                Row r;
                while (fgets(b, sizeof b, f)) if (parse(b, r)) rows.push_back(r);
                fclose(f);
            }
            summarise(rows);
            return rows.empty() ? 1 : 0;
        } else if (!v) { fprintf(stderr, "unknown or incomplete argument %s\n", a.c_str()); return 2; }
        else {
            i++;
            if (a == "--mode") { for (const std::string& s : split(v)) only.insert(s); }
            else if (a == "--without") { for (const std::string& s : split(v)) without.insert(s); }
            else if (a == "--shard") { if (sscanf(v, "%d/%d", &shard, &shards) != 2 || shards < 1 || shard < 0 || shard >= shards) { fprintf(stderr, "--shard i/n, i from 0\n"); return 2; } }
            else if (a == "--snr") { snrs.clear(); for (const std::string& s : split(v)) snrs.push_back(atof(s.c_str())); }
            else if (a == "--seconds") seconds = atof(v);
            else if (a == "--seed") seed = (uint32_t)strtoul(v, nullptr, 10);
            else if (a == "--vary") { vary = true; varySeed = (uint32_t)strtoul(v, nullptr, 10); }
            else if (a == "--trials") trials = atoi(v);
            else if (a == "--noise") noise = atoi(v);
            else if (a == "--out") out = v;
            else if (a == "--skip") gSkip = atof(v);
            else if (a == "--features") features = v;
            else if (a == "--iq") iq = v;
            else if (a == "--rate") iqRate = atof(v);
            else if (a == "--centre") iqCentre = atof(v);
            else if (a == "--at") iqAt = atof(v);
            else { fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
        }
    }
    if (iq) return recording(iq, iqRate, iqCentre, iqAt);
    FILE* fo = out ? fopen(out, "w") : stdout;
    if (!fo) { fprintf(stderr, "cannot write %s\n", out); return 2; }
    FILE* ff = features ? fopen(features, "w") : nullptr;
    if (features) sigid::useLikeness(false);
    if (features && !ff) { fprintf(stderr, "cannot write %s\n", features); return 2; }
    fprintf(fo, "%s\n", kHeader);
    using Clock = std::chrono::steady_clock;
    auto since = [](Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); };

    int index = 0;
    for (Mode m : allModes()) {
        if (!only.empty() && !only.count(m.label)) continue;
        if (index++ % shards != shard) continue;
        if (const char* w = skipReason(m.label)) { fprintf(stderr, "skipped %s: %s\n", m.label.c_str(), w); continue; }
        std::vector<cf32> sig;
        std::string why;
        if (!vary && !render(m, seconds, sig, why)) { fprintf(stderr, "skipped %s: %s\n", m.label.c_str(), why.c_str()); continue; }
        Truth t;
        if (!vary) t = measure(sig, m.rate);
        if (!vary && t.onPower <= 1e-12) { fprintf(stderr, "skipped %s: its test signal is silent in this capture\n", m.label.c_str()); continue; }
        for (int trial = 0; trial < trials; trial++) {
            Rng draw(caseSeed(seed, m.label, trial));
            Field fl(caseSeed(seed, m.label, trial));
            Vary va(caseSeed(varySeed, m.label, trial));
            if (vary && !va.make(m, seconds, sig, t, why)) { fprintf(stderr, "skipped %s, setting %d:%s: %s\n", m.label.c_str(), trial, va.drawn.c_str(), why.c_str()); continue; }
            if (field && !vary) {
                const double keep = gSkip;
                gSkip = keep + fl.r.u(0, 1);
                std::vector<cf32> other;
                if (render(m, seconds, other, why)) { const Truth o = measure(other, m.rate); if (o.onPower > 1e-12) { sig = std::move(other); t = o; } }
                gSkip = keep;
            }
            const double lim = 0.47 * m.rate, off = std::max(0.0, lim - 0.5 * (t.hi - t.lo)), mid = 0.5 * (t.lo + t.hi);
            const double offset = off > 0 ? draw.u(-off, off) - mid : 0, ppm = field ? draw.u(-50, 50) : draw.u(-20, 20);
            const uint32_t noiseSeed = (uint32_t)draw.g();
            std::vector<cf32> base = replace ? std::vector<cf32>(sig.size()) : impair::clock(sig, ppm);
            if (replace) addNoise(base, t.onPower, draw); else impair::shift(base, offset, m.rate);
            const double lo = t.lo + offset, hi = t.hi + offset;
            if (vary && !field && !replace) va.echo(base, m.rate, m.mhz);
            const double wrongLo = va.r.u(-0.1, 0.1), wrongHi = va.r.u(-0.1, 0.1);
            if (field && !replace) {
                if (!without.count("fading")) fl.channel(base, m.rate, m.mhz);
                if (!without.count("neighbour")) fl.neighbour(base, m.rate, lo, hi, t.onPower);
                if (!without.count("slope")) fl.slope(base);
            }
            const double err = field ? fl.r.u(-0.1, 0.1) * (hi - lo) : 0, centre = rf ? m.mhz * 1e6 - offset : 0;
            for (double snr : snrs) {
                std::vector<cf32> x = base;
                Rng nr(noiseSeed);
                addNoise(x, t.onPower / std::pow(10.0, snr / 10) * m.rate / t.width, nr);
                if (field && !without.count("radio")) { Field at = fl; at.radio(x, vary); }
                else if (vary) {
                    float peak = 1e-20f;
                    for (const cf32& v : x) peak = std::max({peak, std::fabs(v.real()), std::fabs(v.imag())});
                    const float g = (float)std::pow(10.0, va.levelDb / 20) / peak;
                    for (cf32& v : x) v *= g;
                }
                if (vary) if (const char* bad = Vary::fault(x)) { fprintf(stderr, "skipped %s, setting %d:%s: %s\n", m.label.c_str(), trial, va.drawn.c_str(), bad); continue; }
                Row r;
                r.label = m.label; r.snr = snr; r.trial = trial; r.widthHz = t.width; r.duty = t.duty; r.offsetHz = offset; r.ppm = ppm;
                const std::clock_t t0 = std::clock();
                std::vector<specx::Proposal> ps;
                if (vary && !band) ps = va.identify(x, m.rate, t, offset, centre, wrongLo, wrongHi, ff != nullptr);
                else if (band) ps.push_back(specx::proposeOne(x.data(), x.size(), m.rate, lo + err, hi + err, centre));
                else { specx::ScanOptions so; so.rfHz = centre; so.keepUnknown |= ff != nullptr; ps = specx::proposeAll(x.data(), x.size(), m.rate, so); }
                r.ms = 1e3 * (double)(std::clock() - t0) / CLOCKS_PER_SEC;
                score(m, ps, centre, lo, hi, r);
                if (ff) printFeatures(ff, m, snr, ps, centre, lo, hi, vary ? trial : -1, field);
                print(fo, r);
                rows.push_back(r);
            }
        }
    }
    static const double kNoiseRates[] = {48e3, 250e3, 2.4e6, 10e6};
    for (int i = 0; i < noise; i++) {
        const double rate = kNoiseRates[i % 4];
        Rng r(caseSeed(seed + (uint32_t)shard * 7919u, "(noise)", i));
        std::vector<cf32> x(seconds > 0 ? (size_t)(rate * seconds) : (size_t)std::min(rate * sigid::captureSeconds(rate), 3.0e6));
        addNoise(x, 0.01, r);
        Row q;
        q.label = "(noise)"; q.trial = i; q.outcome = "noise_ok"; q.widthHz = rate;
        const auto t0 = Clock::now();
        const std::vector<specx::Proposal> ps = specx::proposeAll(x.data(), x.size(), rate);
        q.ms = since(t0);
        q.pieces = (int)ps.size();
        if (!ps.empty()) { q.measured = ps[0].summary; q.sureness = specx::surenessName(ps[0].sureness); }
        if (!ps.empty() && ps[0].sureness > specx::SureNone) { q.outcome = "noise_named"; q.named = ps[0].name; q.namedMode = ps[0].modeId; q.confidence = ps[0].confidence; }
        print(fo, q);
        rows.push_back(q);
    }
    if (out) fclose(fo);
    if (ff) fclose(ff);
    if (rows.empty()) { fprintf(stderr, "no case ran\n"); return 1; }
    summarise(rows);
    return 0;
}
