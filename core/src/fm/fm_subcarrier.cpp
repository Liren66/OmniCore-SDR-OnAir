// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/fm/fm_subcarrier.h"
#include "dect2/fm/fm_rds.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include <mutex>

namespace dect2 {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kScaDev = 6000;   // nominal SCA deviation, Hz
using cd = std::complex<float>;

typedef float V4 __attribute__((vector_size(16)));   // four at a time: two of eight would be split on every arm but AVX2
DECT2_SIMD_BODY V4 load4(const float* p) { V4 v; std::memcpy(&v, p, sizeof v); return v; }
DECT2_SIMD_BODY float sum4(const V4& v) { return (v[0] + v[1]) + (v[2] + v[3]); }

// The real input against a pair of tap sets: the real and the imaginary part
DECT2_SIMD_BODY cd bandDotBody(const float* x, const float* hr, const float* hi, size_t n) {
    V4 a[4] = {}, b[4] = {};
    size_t k = 0;
    for (; k + 16 <= n; k += 16) for (int l = 0; l < 4; l++) { const V4 v = load4(x + k + 4 * l); a[l] += v * load4(hr + k + 4 * l); b[l] += v * load4(hi + k + 4 * l); }
    for (; k + 4 <= n; k += 4) { const V4 v = load4(x + k); a[0] += v * load4(hr + k); b[0] += v * load4(hi + k); }
    float re = 0, im = 0;
    for (; k < n; k++) { re += x[k] * hr[k]; im += x[k] * hi[k]; }
    return cd(re + sum4((a[0] + a[1]) + (a[2] + a[3])), im + sum4((b[0] + b[1]) + (b[2] + b[3])));
}
DECT2_AVX2_DISPATCH(cd, bandDot, (const float* x, const float* hr, const float* hi, size_t n), (x, hr, hi, n))

double windowedSinc(double cut, double t, double u) {   // cut in cycles per sample, t samples from the centre, u 0..1 along the Blackman window
    return (t == 0 ? 2 * cut : std::sin(2 * kPi * cut * t) / (kPi * t)) * (0.42 - 0.5 * std::cos(2 * kPi * u) + 0.08 * std::cos(4 * kPi * u));
}

// A band of the multiplex brought to 0 Hz: mixer, low-pass and decimation in one. The low-pass taps are turned up to the band, so the real input goes
// through them as it is, and only the samples that are kept are turned down to 0 Hz. The same result as an oscillator on every input sample, which
// (six of them) took more time than the filters.
struct BandTap {
    static constexpr int kSparse = 4;
    std::vector<float> hr, hi;
    std::complex<double> z{1, 0}, r{1, 0};
    int dec = 1, cnt = 0, k = 0;
    size_t taps() const { return hr.size(); }
    void design(double w, double cut, int n, int decim) {   // w: the mixer, radians per input sample
        dec = decim; hr.resize((size_t)n); hi.resize((size_t)n);
        std::vector<double> h((size_t)n); double s = 0;
        for (int i = 0; i < n; i++) s += h[(size_t)i] = windowedSinc(cut, i - (n - 1) / 2.0, (double)i / (n - 1));
        for (int i = 0; i < n; i++) {   // i = n - 1: the newest sample
            const std::complex<double> v = h[(size_t)i] / s * std::polar(1.0, -w * (n - 1 - i));   // (polar of a negative tap would be NaN)
            hr[(size_t)i] = (float)v.real(); hi[(size_t)i] = (float)v.imag();
        }
        r = std::polar(1.0, w * dec);
        reset();
    }
    void reset() { z = 1; cnt = 0; k = 0; }
    // x[0 .. n): new samples, with taps() - 1 older ones before them; out(v) for each sample kept
    template <class F> void run(const float* x, size_t n, F out) {
        const size_t back = taps() - 1;
        for (size_t i = (size_t)(dec - 1 - cnt % dec); i < n; i += (size_t)dec) {
            const cd y = bandDot(x + i - back, hr.data(), hi.data(), taps());
            const cd o((float)z.real(), (float)z.imag());
            out(cd(y.real() * o.real() - y.imag() * o.imag(), y.real() * o.imag() + y.imag() * o.real()));
            z = {z.real() * r.real() - z.imag() * r.imag(), z.real() * r.imag() + z.imag() * r.real()};
            if (++k >= 1024) { k = 0; z /= std::abs(z); }
        }
        advance(n);
    }
    // Only the power, of one output in kSparse: enough for a level, and the oscillator does not matter for it
    template <class F> void runPower(const float* x, size_t n, F out) {
        const size_t back = taps() - 1, step = (size_t)(dec * kSparse);
        for (size_t i = step - 1 - (size_t)cnt; i < n; i += step) out(std::norm(bandDot(x + i - back, hr.data(), hi.data(), taps())));
        advance(n);
    }
    void advance(size_t n) { cnt = (int)(((size_t)cnt + n) % (size_t)(dec * kSparse)); }
};
constexpr double kLevelA = 0.003;   // a level's smoothing for each output, and for one in kSparse
const double kLevelSparseA = 1 - std::pow(1 - kLevelA, BandTap::kSparse);

// The RDS2 channel filter and the change to 19 kHz (16 samples a symbol) in one: a table of kPhases positions between two samples, kTaps each. Out of the
// shared first stage (38 kHz and up), so the filter is as long in time as the one straight from the multiplex was.
constexpr int kTaps = 32, kPhases = 128;
constexpr double kSymRate = 1187.5, kOutRate = 16 * kSymRate;

DECT2_SIMD_BODY void interpBody(const cd* in, const float* table, double& pos, double step, size_t n, cd* out) {
    for (size_t o = 0; o < n; o++, pos += step) {
        int i = (int)pos, ph = (int)((pos - i) * kPhases + 0.5);
        if (ph == kPhases) { ph = 0; i++; }
        const float* x = reinterpret_cast<const float*>(in + i); const float* h = table + ph * 2 * kTaps;
        V4 a[4] = {};
        for (int k = 0; k < 2 * kTaps; k += 16) for (int l = 0; l < 4; l++) a[l] += load4(x + k + 4 * l) * load4(h + k + 4 * l);
        const V4 s = (a[0] + a[1]) + (a[2] + a[3]);
        out[o] = cd(s[0] + s[2], s[1] + s[3]);
    }
}
DECT2_AVX2_DISPATCH(void, interp, (const cd* in, const float* table, double& pos, double step, size_t n, cd* out), (in, table, pos, step, n, out))

// The filter matched to the biphase symbol (one period of a sine, 16 samples): z has 15 older samples before the first new one
DECT2_SIMD_BODY void matchedBody(const cd* z, size_t n, cd* out) {
    static const float s0 = (float)std::sin(kPi / 16), s1 = (float)std::sin(3 * kPi / 16), s2 = (float)std::sin(5 * kPi / 16), s3 = (float)std::sin(7 * kPi / 16);
    const float* x = reinterpret_cast<const float*>(z); float* y = reinterpret_cast<float*>(out);
    const float a = s0, b = s1, c = s2, d = s3;
    for (size_t i = 0; i < 2 * n; i++) {
        const float* p = x + i;
        y[i] = a * ((p[0] + p[14]) - (p[16] + p[30])) + b * ((p[2] + p[12]) - (p[18] + p[28])) + c * ((p[4] + p[10]) - (p[20] + p[26])) + d * ((p[6] + p[8]) - (p[22] + p[24]));
    }
}
DECT2_AVX2_DISPATCH(void, matched, (const cd* z, size_t n, cd* out), (z, n, out))

// Whether 0.1 s of matched filter output holds a carrier with data: the direction of y^2 is the same in every symbol (the data is +-1), but for a slow turn
// of twice the carrier's error. Each symbol counts as much as any other, whatever its level: neither an impulse nor lost samples decide.
constexpr int kLookSyms = 120, kLookOut = 16 * kLookSyms, kLookPart = 4, kLookFreqs = 21;   // twice the carrier's error: -50 .. 50 Hz in steps of 5
constexpr float kLookMin = 0.33f;   // of noise one look in thousands gets there
bool carrierIn(const cd* y) {
    constexpr int np = kLookSyms / kLookPart;
    struct Turn { float c[kLookFreqs][np], s[kLookFreqs][np]; Turn() {
        for (int f = 0; f < kLookFreqs; f++) for (int p = 0; p < np; p++) {
            const double a = 2 * kPi * 5 * (f - kLookFreqs / 2) * p * kLookPart / kSymRate;
            c[f][p] = (float)std::cos(a); s[f][p] = (float)std::sin(a);
        }
    } };
    static const Turn turn;
    for (int ph = 0; ph < 16; ph += 2) {
        float re[np] = {}, im[np] = {};
        for (int k = 0; k < kLookSyms; k++) {
            const float a = y[16 * k + ph].real(), b = y[16 * k + ph].imag(), g = 1.f / (a * a + b * b + 1e-30f);
            re[k / kLookPart] += (a * a - b * b) * g; im[k / kLookPart] += 2 * a * b * g;
        }
        for (int f = 0; f < kLookFreqs; f++) {
            float a = 0, b = 0;
            for (int p = 0; p < np; p++) { a += re[p] * turn.c[f][p] + im[p] * turn.s[f][p]; b += im[p] * turn.c[f][p] - re[p] * turn.s[f][p]; }
            if (a * a + b * b > kLookMin * kLookMin * kLookSyms * kLookSyms) return true;
        }
    }
    return false;
}

struct Rds2Chan {
    enum State { kRest, kLook, kAwake };
    double f = 0, fs = 0;      // the carrier, and the rate of the first stage
    State state = kAwake;
    double awakeLeft = 0;      // s without a carrier before it rests
    std::complex<double> z{1, 0}, r8{1, 0}; float turnC[8] = {}, turnS[8] = {}; bool turned = false;   // from the first stage's centre to the carrier
    std::vector<cd> in, mid, y, win;   // the input still needed; the 19 kHz samples; the matched filter's output, and as much of it as a look has
    double pos = 0;
    RdsDecoder rds;            // the bits and blocks of this subcarrier
    RdsDecoder text;           // the name and radio text in the groups that carry them
    Rds2Receiver* files = nullptr;
    int pi = 0;
    double costasPh = 0, costasFr = 0;
    int idx = 0, since = 0, best = 0;
    float energy[16] = {}, symAvg = 0.f;
    int prev = 0;
    std::vector<std::string> last;
    bool changed = true;       // since the last copy for status()
    void configure(double rate, double centre, double fc) {
        f = fc; fs = rate;
        const double w = -2 * kPi * (fc - centre) / fs;
        turned = fc != centre; r8 = std::polar(1.0, 8 * w);
        for (int i = 0; i < 8; i++) { turnC[i] = (float)std::cos(w * i); turnS[i] = (float)std::sin(w * i); }
        rds.setGroupTap([this](const uint16_t b[4], const uint8_t e[4]) {
            changed = true;
            last.push_back(rdsHexGroup(b, e));
            if (last.size() > 8) last.erase(last.begin());
            // An ordinary group has the station's PI in block A (a tunnelled one has 0); an RDS2 group has its function header there
            if (e[0] >= 2) return;
            const int fid = b[0] >> 14, fn = (b[0] >> 8) & 63;
            const bool header = (fid == 0 && (fn & 0x30) == 0x20) || fid == 1 || (fid == 2 && fn == 0);
            if (b[0] != 0 && b[0] != pi && (pi != 0 || header)) {
                if (files && !e[0] && !e[1] && !e[2] && !e[3]) files->group(b);
                return;
            }
            text.onGroup(b, e, 0);
        });
        reset();
    }
    void reset() { rds.reset(); text.reset(); last.clear(); changed = true; clearFilters(); clearLoops(); state = kAwake; awakeLeft = kStayAwake; }
    static constexpr double kStayAwake = 2.0;
    void clearFilters() { z = 1; pos = 0; in.assign(kTaps - 1, cd(0, 0)); mid.assign(15, cd(0, 0)); win.clear(); }
    void clearLoops() { costasPh = costasFr = 0; idx = since = best = 0; std::fill(energy, energy + 16, 0.f); symAvg = 0; prev = 0; }
    void look() { if (state == kRest) { state = kLook; clearFilters(); } }
    void sample(cd v) {
        const int phN = idx & 15;
        const float p = v.real() * v.real() + v.imag() * v.imag();
        energy[phN] += (p - energy[phN]) * 0.01f;
        // the strongest phase, once it is clearly stronger than the one in use: only the one that rose or, when the one in use fell, any
        if (phN == best) { for (int k = 0; k < 16; k++) if (energy[k] > 1.15f * energy[best]) best = k; }
        else if (energy[phN] > 1.15f * energy[best]) best = phN;
        idx++; since++;
        if (since < 8 || ((phN - best + 16) & 15) >= 3) return;
        // Costas loop, updated at the symbol rate: wide until blocks decode (a few Hz of clock error at 76 kHz)
        costasPh += costasFr * since;
        since = 0;
        if (costasPh > kPi) costasPh -= 2 * kPi; else if (costasPh < -kPi) costasPh += 2 * kPi;
        const float c = (float)std::cos(costasPh), s0 = (float)std::sin(costasPh), re = v.real() * c + v.imag() * s0, im = v.imag() * c - v.real() * s0;
        symAvg += (std::fabs(re) - symAvg) * 0.02f;
        const int s = re >= 0 ? 1 : 0;
        const double e = std::max(-1.0, std::min(1.0, (double)(s ? im : -im) / std::max(symAvg, 1e-9f)));
        const double bn = rds.synced ? 5.0 : 20.0, wn = 2 * bn / (0.707 + 1 / (4 * 0.707)), wT = wn / kSymRate;
        costasPh += 2 * 0.707 * wT * e;
        costasFr += wT * wT * e / 16;
        costasFr = std::max(-2 * kPi * 25 / kOutRate, std::min(2 * kPi * 25 / kOutRate, costasFr));
        const bool was = rds.synced; const float ok = rds.okPct;
        rds.pushBit(s ^ prev, std::fabs(re));
        if (rds.synced != was || rds.okPct != ok) changed = true;
        prev = s;
    }
    // Samples of the first stage; gap: they come from lost input, which says nothing about a carrier
    void feed(const cd* x, size_t n, const float* table, bool gap, double secs) {
        if (state == kRest) return;
        if (gap) { if (state == kLook) { clearFilters(); return; } win.clear(); }
        const size_t had = in.size();
        in.resize(had + n);
        cd* o = in.data() + had;
        if (!turned) std::copy(x, x + n, o);
        else for (size_t i = 0; i < n; i += 8) {
            const float a = (float)z.real(), b = (float)z.imag();
            const size_t m = std::min<size_t>(8, n - i);
            for (size_t l = 0; l < m; l++) {
                const float c = a * turnC[l] - b * turnS[l], s = a * turnS[l] + b * turnC[l];
                o[i + l] = cd(x[i + l].real() * c - x[i + l].imag() * s, x[i + l].real() * s + x[i + l].imag() * c);
            }
            z *= m == 8 ? r8 : std::complex<double>(turnC[m], turnS[m]);
        }
        z /= std::abs(z);
        // the outputs whose taps (and one more, when the position rounds up) are all there
        const double step = fs / kOutRate, room = (double)in.size() - kTaps - pos;
        const size_t k = room > 0 ? (size_t)std::ceil(room / step) : 0;
        mid.resize(15 + k); y.resize(k);
        interp(in.data(), table, pos, step, k, mid.data() + 15);
        const size_t used = std::min((size_t)pos, in.size());
        in.erase(in.begin(), in.begin() + (ptrdiff_t)used); pos -= (double)used;
        matched(mid.data(), k, y.data());
        std::copy(mid.end() - 15, mid.end(), mid.begin());
        if (state == kAwake) for (const cd& v : y) sample(v);
        if (!gap) {
            win.insert(win.end(), y.begin(), y.end());
            if (win.size() >= (size_t)kLookOut) {
                const bool there = carrierIn(win.data());
                if (state == kLook) {   // awake from the beginning of the look on, not from its end
                    state = there ? kAwake : kRest;
                    if (there) { clearLoops(); for (const cd& v : win) sample(v); }
                }
                if (there) awakeLeft = kStayAwake;
                win.clear();
            }
            if (state == kAwake && (awakeLeft -= secs) <= 0 && !rds.synced) state = kRest;
        }
    }
};

struct ScaChan {
    double f = 0, fm = 0;
    BandTap lp; int dec = 1;
    cd prev{1, 0}; bool heard = false;   // heard: prev is the output before this one
    double powBand = 0, powWas = 0;      // powWas: a part of a block earlier
    double presT = 0; bool present = false; float snr = 0;
    double deem = 0, deemA = 0, outPos = 0, outStep = 1; float o1 = 0;
    std::vector<float> audio;
    void configure(double rate, double fc) {
        fm = rate; f = fc;
        dec = std::max(1, (int)std::round(rate / 48000.0));
        lp.design(-2 * kPi * fc / rate, 9000.0 / rate, dec * 16 + 1, dec);
        const double fa = rate / dec;
        deemA = 1.0 - std::exp(-1.0 / (150e-6 * fa));
        outStep = fa / 48000.0;
        reset();
    }
    void reset() { lp.reset(); prev = {1, 0}; heard = false; powBand = powWas = 0; presT = 0; present = false; snr = 0; deem = 0; outPos = 0; o1 = 0; audio.clear(); }
    void feed(const float* x, size_t n, bool listen, bool hold) {   // hold: the level stays as it is
        if (!listen) {
            heard = false;
            if (hold) lp.advance(n);
            else lp.runPower(x, n, [&](float p) { powBand += kLevelSparseA * (p - powBand); });
            return;
        }
        const double fa = fm / dec;
        lp.run(x, n, [&](cd v) {
            if (!hold) powBand += kLevelA * (std::norm(v) - powBand);
            if (!heard) { heard = true; prev = v; }
            const float re = v.real() * prev.real() + v.imag() * prev.imag(), im = v.imag() * prev.real() - v.real() * prev.imag();
            const float d = std::atan2(im, re) / (2 * (float)kPi) * (float)fa / (float)kScaDev; prev = v;
            deem += deemA * (d - deem);
            outPos += 1.0;
            while (outPos >= outStep) { outPos -= outStep; const float fr = (float)(1.0 - outPos); audio.push_back(o1 + fr * ((float)deem - o1)); }
            o1 = (float)deem;
        });
    }
    void judge(double refPow, double secs) {   // secs: of input that was not lost
        const double sn = 10 * std::log10(std::max(1e-12, powBand) / std::max(1e-12, refPow));
        snr = (float)sn;
        presT = std::clamp(presT + (sn > 12 ? 1 : -1) * secs, 0.0, 1.0);
        if (presT > 0.5) present = true; else if (presT < 0.1) present = false;
    }
};

// Lost samples: zeros, or the slow end of the DC average the receiver takes off them. A multiplex with anything in it moves more from sample to sample.
bool lostInput(const float* x, size_t n) {   // x[-1] is there
    for (size_t i = 0; i < n; i++) if (!(std::fabs(x[i] - x[(ptrdiff_t)i - 1]) < 1e-5f)) return false;
    return true;
}
}   // namespace

struct FmSubcarriers::Impl {
    double fm = 0;
    // The three RDS2 channels share a first stage around the middle one. Each rests after kStayAwake seconds without a carrier; every kLookEvery seconds
    // the resting ones look at 0.1 s, and one with a carrier goes on from the beginning of that look. The first stage runs while any of them needs it.
    static constexpr double kMiddle = 71250, kLookEvery = 0.35;
    static constexpr size_t kPart = 512;   // input samples at a time
    BandTap first; std::vector<cd> firstOut; std::vector<float> table;
    size_t lookEvery = 1, lookPos = 0;
    double lostFor = 0;                    // s of lost input so far
    std::vector<char> lost;                // for each part of the block
    Rds2Chan r[3]; ScaChan s[2];
    BandTap ref; double refPow = 1e-9, refWas = 1e-9;
    std::vector<float> hist; size_t back = 0;   // the newest `back` samples of the blocks before, then the block: what the filters look back on
    int listen = -1;
    mutable std::mutex mu;
    Rds2Receiver files;                    // decoder thread only
    uint64_t filesSeen = ~0ull;
    std::vector<Rds2File> filesSnap;
    std::vector<std::pair<int, int>> appsSnap;
    Rds2Stream rds2Snap[3];                // copy of the RDS2 state for status(), written only under mu by publishRds2()
    // Copies the decoder's RDS2 state into the snapshot status() reads. Called by the decoder thread once per block (and from configure/reset), so the
    // per-sample loops never take the lock. The live Rds2Chan fields are touched by the decoder thread only.
    void publishRds2() {
        std::lock_guard<std::mutex> lk(mu);
        for (int i = 0; i < 3; i++) {
            Rds2Chan& c = r[i];
            if (!c.changed) continue;
            c.changed = false;
            Rds2Stream& d = rds2Snap[i];
            d.carrierHz = c.f; d.synced = c.rds.synced; d.okPct = c.rds.okPct; d.groups = c.rds.groups;
            d.lastGroups = c.last; d.ps = c.text.ps; d.rt = c.text.rt;
        }
        if (files.changes() != filesSeen) { filesSeen = files.changes(); filesSnap = files.files(); appsSnap = files.applications(); }
    }
    void feedRds2(const float* x, size_t n, bool gap) {
        if (!gap && (lookPos += n) >= lookEvery) { lookPos -= lookEvery; for (auto& c : r) c.look(); }
        bool any = false;
        for (const auto& c : r) any = any || c.state != Rds2Chan::kRest;
        if (!any) return;
        firstOut.clear();
        first.run(x, n, [&](cd v) { firstOut.push_back(v); });
        for (auto& c : r) c.feed(firstOut.data(), firstOut.size(), table.data(), gap, (double)n / fm);
    }
};

FmSubcarriers::FmSubcarriers() : p_(new Impl) {}
FmSubcarriers::~FmSubcarriers() = default;
void FmSubcarriers::configure(double fm) {
    Impl& I = *p_; I.fm = fm;
    static const double rf[3] = {66500, 71250, 76000}; static const double sf[2] = {67000, 92000};
    I.files.reset();
    const int dec = std::max(1, (int)std::floor(fm / 38000.0));
    const double fs = fm / dec;
    // flat over the three channels (+-8 kHz), and down where something would fold to within 12 kHz of the middle
    I.first.design(-2 * kPi * Impl::kMiddle / fm, (fs - 4000) / 2 / fm, 12 * dec, dec);
    I.table.resize((size_t)(kPhases * 2 * kTaps));
    for (int p = 0; p < kPhases; p++) {
        double h[kTaps], sum = 0;
        for (int k = 0; k < kTaps; k++) { const double t = k - (kTaps / 2 - 1) - (double)p / kPhases; sum += h[k] = windowedSinc(3200 / fs, t, t / kTaps + 0.5); }
        for (int k = 0; k < kTaps; k++) { float* t = &I.table[(size_t)(2 * (p * kTaps + k))]; t[0] = t[1] = (float)(h[k] / sum); }
    }
    I.lookEvery = std::max<size_t>(1, (size_t)(Impl::kLookEvery * fm)); I.lookPos = 0;
    for (int i = 0; i < 3; i++) { I.r[i].files = &I.files; I.r[i].configure(fs, Impl::kMiddle, rf[i]); }
    I.publishRds2();
    for (int i = 0; i < 2; i++) I.s[i].configure(fm, sf[i]);
    // the noise reference: the band above everything a station sends (the discriminator noise rises with f^2, so it gives a floor to compare with)
    I.ref.design(-2 * kPi * 108000.0 / fm, 9000.0 / fm, I.s[0].dec * 16 + 1, I.s[0].dec);
    I.back = std::max(I.ref.taps(), I.first.taps());
    for (auto& c : I.s) I.back = std::max(I.back, c.lp.taps());
    I.hist.assign(I.back, 0.f);
}
void FmSubcarriers::reset() { Impl& I = *p_; for (auto& c : I.r) { c.reset(); c.pi = 0; } I.files.reset(); I.publishRds2(); for (auto& c : I.s) c.reset(); I.ref.reset(); I.first.reset(); I.lookPos = 0; I.lostFor = 0; I.hist.assign(I.back, 0.f); I.refPow = I.refWas = 1e-9; }
void FmSubcarriers::setPi(int pi) { for (auto& c : p_->r) c.pi = pi; }
void FmSubcarriers::feed(const float* x, size_t n) {
    Impl& I = *p_;
    if (I.fm <= 0) return;
    I.hist.resize(I.back + n);
    std::copy(x, x + n, I.hist.begin() + (ptrdiff_t)I.back);
    x = I.hist.data() + I.back;
    I.lost.clear();
    for (size_t o = 0; o < n; o += Impl::kPart) {
        const size_t m = std::min(Impl::kPart, n - o);
        I.lost.push_back(lostInput(x + o, m));
        I.feedRds2(x + o, m, I.lost.back());
    }
    I.publishRds2();
    std::lock_guard<std::mutex> lk(I.mu);
    double heard = 0;
    for (size_t o = 0; o < n; o += Impl::kPart) {
        const size_t m = std::min(Impl::kPart, n - o);
        const bool gap = I.lost[o / Impl::kPart], hold = gap || I.lostFor > 0;   // the edges of a gap are a click in every band: neither part with one counts
        if (gap && I.lostFor == 0) { I.refPow = I.refWas; for (auto& c : I.s) c.powBand = c.powWas; }
        if (!hold) { I.refWas = I.refPow; for (auto& c : I.s) c.powWas = c.powBand; }
        if (hold) I.ref.advance(m);
        else { I.ref.runPower(x + o, m, [&](float p) { I.refPow += kLevelSparseA * (p - I.refPow); }); heard += (double)m / I.fm; }
        I.lostFor = gap ? I.lostFor + (double)m / I.fm : 0;
        for (int i = 0; i < 2; i++) I.s[i].feed(x + o, m, I.listen == i, hold);
    }
    // a gap keeps what was there before it, until it is no gap any more but the end of the signal
    for (auto& c : I.s) { if (I.lostFor > 2) { c.present = false; c.presT = 0; c.snr = 0; } else c.judge(I.refPow, heard); }
    std::copy(I.hist.end() - (ptrdiff_t)I.back, I.hist.end(), I.hist.begin());
}
FmSubcarrierStatus FmSubcarriers::status() const {
    const Impl& I = *p_;
    FmSubcarrierStatus st;
    std::lock_guard<std::mutex> lk(I.mu);
    for (int i = 0; i < 3; i++) st.rds2[i] = I.rds2Snap[i];
    st.files = I.filesSnap; st.apps = I.appsSnap;
    for (int i = 0; i < 2; i++) { const ScaChan& c = I.s[i]; st.sca[i].carrierHz = c.f; st.sca[i].present = c.present; st.sca[i].snrDb = c.snr; }
    return st;
}
void FmSubcarriers::setScaListen(int ch) { std::lock_guard<std::mutex> lk(p_->mu); p_->listen = ch; }
int FmSubcarriers::scaListen() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->listen; }
void FmSubcarriers::takeScaAudio(std::vector<float>& out) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->listen >= 0 && p_->listen < 2) { auto& a = p_->s[p_->listen].audio; out.insert(out.end(), a.begin(), a.end()); a.clear(); }
}

} // namespace dect2
