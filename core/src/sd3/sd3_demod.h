// Demodulator of the SatDump tier 3 links: a copy of the one in wxsat_rx.cpp (kept separate: that file is changing on other branches) with OQPSK and FSK added.
// Written for OnAir; link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/rrc.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2::sd3 {
using math::kPi;
using cfp = std::complex<float>;

// sum of h[k] x[k], k < n, in eight running sums (they vectorise and pipeline; one running sum waited on each add: 4.1, docs/CPU-4.1.md)
inline float dot8(const float* h, const float* x, int n) {
    float a[8] = {};
    int k = 0;
    for (; k + 8 <= n; k += 8)
        for (int j = 0; j < 8; j++) a[j] += h[k + j] * x[k + j];
    for (; k < n; k++) a[0] += h[k] * x[k];
    return ((a[0] + a[1]) + (a[2] + a[3])) + ((a[4] + a[5]) + (a[6] + a[7]));
}

// Decimating FIR, complex data, doubled ring
struct FirDec {
    std::vector<float> taps, re, im;
    int pos = 0, n = 0, dec = 1, cnt = 0;
    void design(int ratio, double cutoffNorm /* cycles a sample */) {
        dec = std::max(1, ratio);
        n = std::max(3, 12 * dec + 1);
        taps.assign((size_t)n, 0);
        double sum = 0;
        for (int i = 0; i < n; i++) {
            const double t = i - (n - 1) / 2.0;
            const double s = t == 0 ? 2 * cutoffNorm : std::sin(2 * kPi * cutoffNorm * t) / (kPi * t);
            const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
            taps[(size_t)i] = (float)(s * w);
            sum += taps[(size_t)i];
        }
        for (auto& v : taps) v /= (float)sum;
        re.assign((size_t)n * 2, 0); im.assign((size_t)n * 2, 0);
        pos = 0; cnt = 0;
    }
    void clear() { std::fill(re.begin(), re.end(), 0.f); std::fill(im.begin(), im.end(), 0.f); pos = 0; cnt = 0; }
    bool push(cfp x, cfp& out) {
        pos = (pos == 0 ? n : pos) - 1;
        re[(size_t)pos] = re[(size_t)pos + n] = x.real();
        im[(size_t)pos] = im[(size_t)pos + n] = x.imag();
        if (++cnt < dec) return false;
        cnt = 0;
        out = {dot8(taps.data(), &re[(size_t)pos], n), dot8(taps.data(), &im[(size_t)pos], n)};
        return true;
    }
};

// Symmetric matched filter
struct Rrc {
    std::vector<float> h, re, im;
    int n = 0, pos = 0;
    void design(double sps, double alpha) {
        const int half = std::max(4, (int)std::ceil(4 * sps));
        n = 2 * half + 1;
        h.resize((size_t)n);
        double e = 0;
        for (int i = 0; i < n; i++) { h[(size_t)i] = (float)dsp::rrc((i - half) / sps, alpha); e += h[(size_t)i] * h[(size_t)i]; }
        for (auto& v : h) v /= (float)std::sqrt(e);
        re.assign((size_t)n * 2, 0); im.assign((size_t)n * 2, 0);
        pos = 0;
    }
    void clear() { std::fill(re.begin(), re.end(), 0.f); std::fill(im.begin(), im.end(), 0.f); pos = 0; }
    cfp push(cfp x, bool complexIn) {
        pos = (pos == 0 ? n : pos) - 1;
        re[(size_t)pos] = re[(size_t)pos + n] = x.real();
        const float a = dot8(h.data(), &re[(size_t)pos], n);
        if (!complexIn) return {a, 0};
        im[(size_t)pos] = im[(size_t)pos + n] = x.imag();
        return {a, dot8(h.data(), &im[(size_t)pos], n)};
    }
};

constexpr size_t kCheck = 1024;
inline bool nonFinite(float v) { return (std::bit_cast<uint32_t>(v) & 0x7F800000u) == 0x7F800000u; }
inline bool allFinite(const cf32* x, size_t n) {
    const float* f = reinterpret_cast<const float*>(x);
    uint32_t most = 0;
    for (size_t i = 0; i < 2 * n; i++) most = std::max(most, std::bit_cast<uint32_t>(f[i]) & 0x7F800000u);
    return most != 0x7F800000u;
}
inline void zeroNonFinite(cf32* x, size_t n) {
    for (size_t at = 0; at < n; at += kCheck) {
        const size_t end = std::min(n, at + kCheck);
        if (allFinite(x + at, end - at)) continue;
        for (size_t i = at; i < end; i++) if (nonFinite(x[i].real()) || nonFinite(x[i].imag())) x[i] = cf32(0, 0);
    }
}

enum Mod { Pm, Bpsk, Qpsk, Oqpsk, Fsk };

inline void loopGains(double bl, double zeta, double& a, double& b) {
    const double w = bl / (zeta + 1.0 / (4 * zeta));
    const double d = 1 + 2 * zeta * w + w * w;
    a = 4 * zeta * w / d; b = 4 * w * w / d;
}

class Demod {
public:
    double inRate = 0, sym = 0, offsetHz = 0, decRate = 0;
    Mod mod = Bpsk;
    bool acquired = false, acqPending = false;
    double cfoCoarse = 0;
    float agc = 1, carrierLock = 0, snrDb = 0;
    float turns = 0;                    // how often a symbol has the other sign than the one before: half of them with data, none on a carrier
    std::vector<std::pair<float, float>> cons;
    size_t consPos = 0;
    double acqPeak = 0;
    std::function<void(float)> onFsk;   // FSK: the discriminator output, before the matched filter and the clock

    // Rest on noise (canRest, set before configure): the raw samples are only kept, and every kLookEvery of signal the power-law spectrum of the
    // last few milliseconds is looked at. With a carrier line in it the loops start on the samples kept, so the start of a signal is not lost.
    static constexpr double kLookEvery = 0.05;
    // the line against the spectrum next to it, over kLookBlocks transforms: noise shaped by a filter has a hump there, not a line
    static constexpr double kGatePeak = 7.0;
    static constexpr double kSameLineRest = 2.0;   // seconds a line that is not ours is left alone, unless it grows
    static constexpr double kWatchEvery = 0.25;    // awake without frames (watch): seconds between two looks
    // everyLink (S-band CCSDS, set before configure): links that decode far below where the fourth power shows a line. See signalLine().
    static constexpr double kGateLine = 8.0, kGateClock = 6.0, kGatePair = 5.0;   // about one wake an hour on noise, each
    static constexpr double kLookSec = 0.11, kRound = 3, kRoundSec = 0.2;   // a slow link gets shorter transforms; the time from look to look, in looks and at most
    bool everyLink = false;
    bool canRest = false, resting = false, watch = false;
    int gone = 0;                       // looks in a row that found no line while watching
    double linePeak = 0;                // the line of the last look that found one
    uint64_t worked = 0;                // input samples that went through the loops
    std::function<void()> onWake;       // before the first symbol after a rest
    // rest again. remember: the line is not ours, it does not wake the loops for a while
    void giveUp(bool remember) {
        resting = true; keep_.clear(); need_ = lookLen_;
        failLeft_ = remember ? (int64_t)(kSameLineRest * inRate) : 0; failOff_ = lineOff_; failPeak_ = linePeak;
        cfoCoarse = 0; startLoops(); watch = false; gone = 0;
        carrierLock = 0; snrDb = 0; turns = 0; cons.clear(); consPos = 0;
    }

    void configure(double rate, double symbolRate, Mod m, double alpha) {
        inRate = rate; sym = symbolRate; mod = m; alpha_ = alpha;
        int ratio = (int)std::floor(rate / (4.0 * sym));
        if (ratio < 2) ratio = 1;
        ratio_ = ratio;
        decRate = rate / ratio;
        if (ratio > 1) fir_.design(ratio, 0.5 / ratio * 0.95);
        spsNom_ = decRate / sym;
        rrc_.design(spsNom_, alpha);
        // loop bandwidths per symbol
        loopGains(m == Pm ? 0.004 * (spsNom_ / 4.0) : m == Bpsk ? 0.008 : 0.005, 0.707, cA_, cB_);
        tBl_ = m == Fsk ? 0.02 : 0.006;
        lookLog_ = kAcqLog;
        if (everyLink) while (lookLog_ > 12 && (double)kLookBlocks * (1 << lookLog_) / decRate > kLookSec) lookLog_--;
        lookLen_ = ((size_t)kLookBlocks << lookLog_) * (size_t)ratio_;
        roundLen_ = std::max(lookLen_, (size_t)(kLookEvery * inRate));
        if (everyLink && ratio > 1) roundLen_ = std::max(roundLen_, (size_t)std::min(kRound * (double)lookLen_, kRoundSec * inRate));
        resetAll();
    }
    void setOffset(double hz) { if (hz != offsetHz) failLeft_ = 0; offsetHz = hz; updateStep(); }   // the line left alone was at the old offset
    void resetAll() {
        fir_.clear(); rrc_.clear();
        rot_ = 1; for (auto& h : h_) h = 0;
        acquired = (mod == Fsk); acq_.clear(); acq_.reserve(kAcq); cfoCoarse = 0; updateStep();
        prevFsk_ = {1, 0}; fskDc_ = 0; fskAvg_ = 0; prevI_ = 0; oqHave_ = false;
        startLoops();
        resting = canRest; keep_.clear(); need_ = lookLen_; failLeft_ = 0; failOff_ = 0; failPeak_ = linePeak = lineOff_ = 0; worked = 0; watch = false; gone = 0;
        carrierLock = 0; snrDb = 0; turns = 0; meanAbs_ = 0; varAbs_ = 0;
        cons.clear(); consPos = 0;
    }
    size_t kept() const { return keep_.size(); }
    void reacquire() { acquired = (mod == Fsk); acq_.clear(); }
    double currentCfo() const { return cfoCoarse + freq_ * decRate / (2 * kPi); }

    template<class S> void feed(const cf32* x, size_t n, S&& sink) {
        while (resting && n > 0) {
            const size_t k = std::min(n, need_ - keep_.size());
            keep(x, k);
            x += k; n -= k; failLeft_ = std::max<int64_t>(0, failLeft_ - (int64_t)k);
            if (keep_.size() < need_) return;
            double off = 0;
            const double peak = look(keep_.data() + (keep_.size() - lookLen_), lookLen_, off);
            if (peak >= gate() && !ignored(off, peak)) wake(off, peak, sink);
            else {   // the end stays: a signal may have begun in it, too short to show
                keep_.erase(keep_.begin(), keep_.end() - (std::ptrdiff_t)lookLen_);
                need_ = lookLen_ + roundLen_;
            }
        }
        if (n == 0) return;
        if (!canRest || !watch) { if (canRest) { keep_.clear(); toWatch_ = 0; gone = 0; } run(x, n, sink); return; }
        while (n > 0) {
            size_t k = (size_t)std::min<int64_t>((int64_t)n, toWatch_);
            if (toWatch_ == 0) { k = std::min(n, lookLen_ - keep_.size()); keep(x, k); } else toWatch_ -= (int64_t)k;
            run(x, k, sink);
            x += k; n -= k;
            if (keep_.size() < lookLen_) continue;
            double off = 0;
            const double peak = look(keep_.data(), lookLen_, off);
            keep_.clear(); toWatch_ = (int64_t)(kWatchEvery * inRate);
            if (!(peak >= gate())) { gone++; continue; }
            gone = 0; linePeak = peak; lineOff_ = off;
            if (carrierSeen_ && std::fabs(off - currentCfo()) > 0.005 * sym) { cfoCoarse = off; startLoops(); }   // the loops ran away from the line
        }
    }

    // The recording ends: what is kept since the last look gets one too. whole: nothing but these samples was ever fed; they are
    // demodulated in any case when they are too few for a look. Without a line nothing changes, more samples may follow.
    template<class S> void flush(bool whole, S&& sink) {
        if (!resting || keep_.empty() || keep_.size() == lookLen_) return;   // that one was looked at
        const size_t n = std::min(keep_.size(), lookLen_);
        double off = 0;
        const double peak = look(keep_.data() + (keep_.size() - n), n, off);
        if (n < lookLen_ && whole) wake(off, peak, sink);
        else if (peak >= (n < lookLen_ ? gate() * kGateShort / kGatePeak : gate()) && !ignored(off, peak)) wake(off, peak, sink);
    }

private:
    double gate() const { return everyLink ? 1.0 : kGatePeak; }   // signalLine() gives its lines in units of their gates
    static constexpr double kSamePlace = 2000;   // Hz
    static constexpr double kGateShort = 20;     // fewer transforms to average: the peaks of noise are higher
    bool ignored(double off, double peak) const { return failLeft_ > 0 && std::fabs(off - failOff_) < kSamePlace && peak < 1.5 * failPeak_; }
    void keep(const cf32* x, size_t n) {
        keep_.insert(keep_.end(), x, x + n);
        zeroNonFinite(keep_.data() + (keep_.size() - n), n);
    }
    template<class S> void wake(double off, double peak, S&& sink) {
        cfoCoarse = off; linePeak = peak; lineOff_ = off; startLoops();
        resting = false; acquired = true;
        if (onWake) onWake();
        const size_t from = signalStart();
        run(keep_.data() + from, keep_.size() - from, sink);
        keep_.clear(); toWatch_ = 0;
    }

    // a NaN or an infinite sample would stay in the filters and the loops for good
    template<class S> void run(const cf32* x, size_t n, S&& sink) {
        worked += n;
        cf32 clean[kCheck];
        for (size_t k; n > 0; x += k, n -= k) {
            k = std::min(n, kCheck);
            const cf32* from = x;
            if (!allFinite(x, k)) { std::copy(x, x + k, clean); zeroNonFinite(clean, k); from = clean; }
            loops(from, k, sink);
        }
    }

    template<class S> void loops(const cf32* x, size_t n, S&& sink) {
        for (size_t i = 0; i < n; i++) {
            rot_ *= step_;
            if (((++renorm_) & 4095) == 0) rot_ /= std::abs(rot_);
            cfp v = cfp(x[i].real(), x[i].imag()) * rot_;
            cfp y;
            if (ratio_ == 1) y = v; else if (!fir_.push(v, y)) continue;
            sample(y, sink);
        }
    }

    static constexpr int kAcqLog = 15, kAcq = 1 << kAcqLog, kLookBlocks = 4;
    int lookLog_ = kAcqLog;             // of the transforms of a look
    bool carrierSeen_ = true;           // the last look gives the carrier too, not only that there is a signal
    std::vector<cf32> keep_;            // the raw samples since the last look, and that look's
    size_t lookLen_ = 0, roundLen_ = 0, need_ = 0;
    int64_t failLeft_ = 0, toWatch_ = 0;
    double failOff_ = 0, failPeak_ = 0, lineOff_ = 0;
    bool lastUp_ = false;
    FirDec lookFir_;
    std::vector<cfp> acq_;
    FirDec fir_;
    Rrc rrc_;
    int ratio_ = 1;
    double spsNom_ = 2, sps_ = 2, alpha_ = 0.5, cA_ = 0.01, cB_ = 1e-4, tBl_ = 0.005;
    double phase_ = 0, freq_ = 0, t_ = 1;
    std::complex<double> rotD_{1, 0};
    cfp rot_{1, 0}, step_{1, 0};
    uint32_t renorm_ = 0;
    cfp h_[4];
    int strobePh_ = 0;
    cfp lastStrobe_{0, 0}, mid_{0, 0};
    float meanAbs_ = 0, varAbs_ = 0;
    cfp prevFsk_{1, 0};
    float fskDc_ = 0, fskAvg_ = 0, prevI_ = 0;
    bool oqHave_ = false;
    void updateStep() {
        const double w = -2 * kPi * (offsetHz + cfoCoarse) / inRate;
        step_ = cfp((float)std::cos(w), (float)std::sin(w));
    }

    void startLoops() {
        fir_.clear(); rrc_.clear();
        for (auto& h : h_) h = 0;
        rot_ = 1; updateStep();
        phase_ = 0; freq_ = 0; t_ = spsNom_ / 2; strobePh_ = 0; lastStrobe_ = 0; mid_ = 0; sps_ = spsNom_;
        oqHave_ = false; agc = 0.1f; meanAbs_ = 0; varAbs_ = 0;
    }

    // The line of the signal in these raw samples, against the spectrum next to it (under kGatePeak: none). off: its carrier against offsetHz.
    double look(const cf32* x, size_t n, double& off) {
        std::vector<cfp> y;
        narrowed(x, n, y);
        if (everyLink) return signalLine(y, off);
        if (powerLine(y, off) < kGatePeak) return 0;
        // a steady carrier has a line in every power: without the carriers the line of a signal is still there
        dropCarriers(y);
        return powerLine(y, off);
    }

    // mixed to offsetHz, filtered and decimated as for the loops
    void narrowed(const cf32* x, size_t n, std::vector<cfp>& y) {
        y.reserve(n / (size_t)ratio_ + 1);
        const double w = -2 * kPi * offsetHz / inRate;
        const cfp st((float)std::cos(w), (float)std::sin(w));
        cfp rot(1, 0);
        if (ratio_ > 1) lookFir_ = fir_;   // the same filter; it is clear during a rest
        for (size_t i = 0; i < n; i++) {
            cfp v(x[i].real() * rot.real() - x[i].imag() * rot.imag(), x[i].real() * rot.imag() + x[i].imag() * rot.real());
            rot = cfp(rot.real() * st.real() - rot.imag() * st.imag(), rot.real() * st.imag() + rot.imag() * st.real());
            if ((i & 1023) == 1023) rot /= std::abs(rot);
            if (ratio_ == 1 || lookFir_.push(v, v)) y.push_back(v);
        }
    }

    // Where in keep_ the signal just found begins: the loops wander on the noise before it and then take longer. The line is followed back in
    // short pieces (1: noise); the start is where the sum of what they have above a quarter of the line is largest. Not clear: everything.
    size_t signalStart() {
        constexpr size_t kPiece = 4096;
        if (ratio_ > 1 && !everyLink) return 0;   // the line is buried in the noise of the whole band there
        if (!carrierSeen_) return 0;
        if (ratio_ > 1) {
            std::vector<cfp> y;
            narrowed(keep_.data(), keep_.size(), y);
            return lineStart(y, cfoCoarse / decRate, (size_t)1 << (lookLog_ - 4)) * (size_t)ratio_;
        }
        return lineStart(keep_, (offsetHz + cfoCoarse) / inRate, kPiece);
    }
    // in x; carrier: in cycles a sample
    template<class V> size_t lineStart(const V& x, double carrier, size_t kPiece) const {
        const int mult = mod == Pm ? 1 : mod == Bpsk ? 2 : 4;   // a residual carrier is a line itself
        const double w = -2 * kPi * std::remainder(mult * carrier, 1.0);
        const cfp st((float)std::cos(w), (float)std::sin(w));
        const size_t pieces = x.size() / kPiece;
        std::vector<double> m(pieces);
        for (size_t p = 0; p < pieces; p++) {
            cfp rot(1, 0), sum(0, 0);
            for (size_t i = p * kPiece; i < (p + 1) * kPiece; i++) {
                cfp v = x[i] / std::sqrt(std::norm(x[i]) + 1e-20f);
                for (int k = mult; k > 1; k /= 2) v *= v;
                sum += v * rot; rot *= st;
            }
            m[p] = (double)std::norm(sum) / kPiece;
        }
        const size_t inLook = std::min(pieces, lookLen_ / (x.size() == keep_.size() ? 1 : (size_t)ratio_) / kPiece);
        double line = 0;
        for (size_t p = pieces - inLook; p < pieces; p++) line += m[p] / (double)inLook;
        if (line < 4) return 0;
        double acc = 0, top = 0;
        size_t from = pieces;
        for (size_t p = pieces; p-- > 0;) { acc += std::min(m[p], line) - (1 + (line - 1) / 4); if (acc > top) { top = acc; from = p; } }
        return from == pieces || from < 2 ? 0 : (from - 1) * kPiece;   // a piece early
    }

    // The strongest line in the power-law spectrum against the bins next to it
    double powerLine(const std::vector<cfp>& y, double& off) const {
        const int N = 1 << lookLog_;
        constexpr int kGuard = 16, kNear = 256;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N, 0.f), win((size_t)N);
        for (int i = 0; i < N; i++) win[(size_t)i] = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / N);
        const int mult = mod == Pm ? (everyLink ? 2 : 1) : mod == Bpsk ? 2 : 4;
        for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)N) {
            const float* v = reinterpret_cast<const float*>(y.data() + at);
            for (int i = 0; i < N; i++) {
                float a = v[2 * i], c = v[2 * i + 1];
                const float g = 1.f / std::sqrt(a * a + c * c + 1e-20f);   // by the amplitude first: the power of a weak input is not lost
                a *= g; c *= g;
                for (int m = mult; m > 1; m /= 2) { const float t = a * a - c * c; c = 2 * a * c; a = t; }
                re[(size_t)i] = a * win[(size_t)i]; im[(size_t)i] = c * win[(size_t)i];
            }
            fftSplit(re.data(), im.data(), lookLog_, false);
            for (int i = 0; i < N; i++) pow[(size_t)i] += re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        }
        const auto bin = [&](int k) { return pow[(size_t)((k + 2 * N) % N)]; };
        const int maxBin = (int)(0.45 * N);
        int best = 0;
        for (int k = -maxBin; k <= maxBin; k++) if (bin(k) > bin(best)) best = k;
        double side = 0;
        for (int d = kGuard + 1; d <= kNear; d++) side += bin(best - d) + bin(best + d);
        const double l = bin(best - 1), c = bin(best), r = bin(best + 1), d = 2 * c - l - r;
        off = (best + (d > 0 ? 0.5 * (r - l) / d : 0)) * decRate / N / mult;
        return c / std::max(1e-9, side / (2 * (kNear - kGuard)));
    }

    // everyLink: a signal in the channel is told by what only its data make, steady carriers are taken out first. At least 1: there is one.
    //   BPSK: the line at twice the carrier. PM with a residual carrier: the same line of its data, a carrier alone may be anybody's.
    //   QPSK: the line at four times the carrier, or that of the envelope at the symbol rate, which is there at lower levels.
    //   OQPSK: the square has two lines, a symbol rate above and below twice the carrier.
    double signalLine(std::vector<cfp>& y, double& off) {
        dropCarriers(y);
        carrierSeen_ = true;
        if (mod == Oqpsk) return clockPair(y, off) / kGatePair;
        const double line = powerLine(y, off) / kGateLine;
        if (mod != Qpsk || line >= 1) return line;
        off = 0; carrierSeen_ = false;
        return clockLine(y) / kGateClock;
    }

    // Spectrum of |y|^2 (square false) or y^2, the transforms of a look added up
    std::vector<float> squareSpectrum(const std::vector<cfp>& y, bool square) const {
        const int N = 1 << lookLog_;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N, 0.f);
        for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)N) {   // y has the window of dropCarriers
            const float* v = reinterpret_cast<const float*>(y.data() + at);
            for (int i = 0; i < N; i++) {
                const float a = v[2 * i], c = v[2 * i + 1];
                re[(size_t)i] = square ? a * a - c * c : a * a + c * c;
                im[(size_t)i] = square ? 2 * a * c : 0.f;
            }
            fftSplit(re.data(), im.data(), lookLog_, false);
            for (int i = 0; i < N; i++) pow[(size_t)i] += re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        }
        return pow;
    }

    double clockLine(const std::vector<cfp>& y) const {
        constexpr int kGuard = 16, kNear = 256;
        const int N = 1 << lookLog_, mid = (int)std::lround(sym / decRate * N);
        const std::vector<float> pow = squareSpectrum(y, false);
        const auto bin = [&](int k) { return (double)pow[(size_t)((k + 2 * N) % N)]; };
        double top = 0, side = 0;
        for (int k = -2; k <= 2; k++) top = std::max(top, bin(mid + k));
        for (int d = kGuard + 1; d <= kNear; d++) side += bin(mid - d) + bin(mid + d);
        return side > 0 ? top / (side / (2 * (kNear - kGuard))) : 0;
    }

    double clockPair(const std::vector<cfp>& y, double& off) const {
        constexpr int kNear = 128;
        const int N = 1 << lookLog_, step = (int)std::lround(sym / decRate * N), maxBin = (int)(0.45 * N / 2);
        const std::vector<float> pow = squareSpectrum(y, true);
        std::vector<double> sum((size_t)(N + 2 * kNear) + 1, 0.0);
        for (int k = 0; k < N + 2 * kNear; k++) sum[(size_t)k + 1] = sum[(size_t)k] + (double)pow[(size_t)((k - kNear + N) % N)];
        const auto rel = [&](int k) {   // against the bins around it
            const int j = (k + 2 * N) % N;
            const double around = sum[(size_t)(j + 2 * kNear)] - sum[(size_t)j];
            return around > 0 ? (double)pow[(size_t)j] * (2 * kNear) / around : 0.0;
        };
        double top = 0;
        int best = 0;
        for (int k = -maxBin; k <= maxBin; k++) { const double v = 0.5 * (rel(k - step) + rel(k + step)); if (v > top) { top = v; best = k; } }
        off = best * decRate / N / 2;
        return top;
    }

    // Bins that stand far above their neighbours are carriers (a modulated signal is flat over so few bins)
    void dropCarriers(std::vector<cfp>& y) const {
        const int N = 1 << lookLog_;
        constexpr int kGuard = 16, kNear = 64;
        std::vector<float> re((size_t)N), im((size_t)N);
        std::vector<double> sum((size_t)(N + 2 * kNear) + 1);
        for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)N) {
            for (int i = 0; i < N; i++) {
                const float g = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / N);
                re[(size_t)i] = y[at + (size_t)i].real() * g; im[(size_t)i] = y[at + (size_t)i].imag() * g;
            }
            fftSplit(re.data(), im.data(), lookLog_, false);
            const auto p = [&](int k) { const size_t j = (size_t)((k + N) % N); return (double)re[j] * re[j] + (double)im[j] * im[j]; };
            sum[0] = 0;
            for (int k = 0; k < N + 2 * kNear; k++) sum[(size_t)k + 1] = sum[(size_t)k] + p(k - kNear);
            std::vector<int> drop;
            for (int k = 0; k < N; k++) {   // sum[k + kNear] holds the bins before k
                const double lo = sum[(size_t)(k + kNear - kGuard)] - sum[(size_t)k], hi = sum[(size_t)(k + 2 * kNear)] - sum[(size_t)(k + kNear + kGuard)];
                if (p(k) * (2 * (kNear - kGuard)) > 30 * (lo + hi)) drop.push_back(k);
            }
            for (int k : drop) re[(size_t)k] = im[(size_t)k] = 0;
            fftSplit(re.data(), im.data(), lookLog_, true);
            for (int i = 0; i < N; i++) y[at + (size_t)i] = cfp(re[(size_t)i], im[(size_t)i]);
        }
    }

    void acquire() {
        const int log2n = 15, N = 1 << log2n;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N);
        const int mult = mod == Pm ? 1 : mod == Bpsk ? 2 : 4;   // OQPSK: the fourth power still shows the line at 4 fc (weaker)
        for (int i = 0; i < N; i++) {
            cfp v = acq_[(size_t)i];
            cfp w = mod == Pm ? v : mod == Bpsk ? v * v : (v * v) * (v * v);
            w /= std::max(1e-7f, std::abs(w));   // limits strong interference
            const float win = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / N);
            re[(size_t)i] = w.real() * win; im[(size_t)i] = w.imag() * win;
        }
        fftSplit(re.data(), im.data(), log2n, false);
        for (int i = 0; i < N; i++) pow[(size_t)i] = re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        const double maxHz = std::min(0.45 * decRate / mult * 1.0, mod == Pm ? 0.45 * sym : 0.45 * decRate / mult);
        const int maxBin = (int)(maxHz * mult / decRate * N);
        int best = 0; float bv = 0;
        double total = 0;
        for (int k = -maxBin; k <= maxBin; k++) { const float v = pow[(size_t)((k + N) % N)]; total += v; if (v > bv) { bv = v; best = k; } }
        acqPeak = bv / std::max(1e-9, total / (2 * maxBin + 1));
        double delta = 0;
        if (acqPeak > 6) {
            const float l = pow[(size_t)((best - 1 + N) % N)], c = bv, r = pow[(size_t)((best + 1 + N) % N)];
            const double d = 2 * c - l - r;
            delta = d > 0 ? 0.5 * (r - l) / d : 0;
            cfoCoarse += (best + delta) * decRate / N / mult;
        }
        updateStep();
        phase_ = 0; freq_ = 0;
        acquired = true;
    }

    template<class S> void sample(cfp y, S&& sink) {
        if (!acquired) {
            acq_.push_back(y);
            if ((int)acq_.size() >= kAcq) { acquire(); acq_.clear(); }
            return;
        }
        cfp v;
        if (mod == Fsk) {                                        // discriminator, a slow mean for the Doppler, the matched filter
            const cfp d = y * std::conj(prevFsk_);
            prevFsk_ = y;
            float f = std::atan2(d.imag(), d.real()) * (float)(decRate / (kPi * sym));
            const float dcA = (float)std::min(0.5, 1.0 / (60.0 * spsNom_));
            fskDc_ += dcA * (f - fskDc_);
            f -= fskDc_;
            if (onFsk) { onFsk(f); return; }
            fskAvg_ += 0.002f * (std::fabs(f) - fskAvg_);
            carrierLock += 0.0005f * (std::min(1.f, fskAvg_ * 2.f) - carrierLock);
            h_[0] = h_[1]; h_[1] = h_[2]; h_[2] = h_[3]; h_[3] = rrc_.push(cfp(f, 0), false);
            t_ -= 1.0;
            while (t_ <= 0) {
                const float dt = (float)-t_;
                const float mu = 1.f - dt;
                const cfp a = interp(mu);
                event(a, sink);
            }
            return;
        }
        // carrier
        const cfp nco((float)std::cos(phase_), (float)-std::sin(phase_));
        v = y * nco;
        if (mod == Pm) {
            const float e = std::atan2(v.imag(), v.real());
            freq_ += cB_ * e * 0.5f;
            phase_ += freq_ + cA_ * e * 0.5f;
            carrierLock += 0.0005f * (std::cos(e) * std::cos(e) - carrierLock);
            v = rrc_.push(cfp(v.imag(), 0), false);
        } else {
            phase_ += freq_;
            v = rrc_.push(v, true);
        }
        if (phase_ > 2 * kPi) phase_ -= 2 * kPi; else if (phase_ < -2 * kPi) phase_ += 2 * kPi;
        h_[0] = h_[1]; h_[1] = h_[2]; h_[2] = h_[3]; h_[3] = v;
        t_ -= 1.0;
        while (t_ <= 0) {
            const float d = (float)-t_;
            const float mu = 1.f - d;
            const cfp a = interp(mu);
            event(a, sink);
        }
    }

    cfp interp(float mu) const {
        const float c0 = -mu * (mu - 1) * (mu - 2) / 6, c1 = (mu + 1) * (mu - 1) * (mu - 2) / 2, c2 = -(mu + 1) * mu * (mu - 2) / 2, c3 = (mu + 1) * mu * (mu - 1) / 6;
        return h_[0] * c0 + h_[1] * c1 + h_[2] * c2 + h_[3] * c3;
    }

    template<class S> void event(cfp a, S&& sink) {
        if (strobePh_ == 0) { mid_ = a; strobePh_ = 1; t_ += sps_ * 0.5; return; }
        strobePh_ = 0;
        const float mag2 = std::max(1e-9f, std::abs(a) * std::abs(a));
        agc += 0.002f * (std::sqrt(mag2 / (mod == Qpsk ? 2 : 1)) - agc);
        const float midI = mid_.real(), midQ = mid_.imag();
        // Gardner
        float e;
        if (mod == Qpsk) e = (lastStrobe_.real() - a.real()) * midI + (lastStrobe_.imag() - a.imag()) * midQ;
        else e = (lastStrobe_.real() - a.real()) * midI;
        e /= std::max(1e-6f, agc * agc);
        lastStrobe_ = a;
        e = std::clamp(e, -1.f, 1.f);
        double wA, wB;
        loopGains(tBl_, 0.9, wA, wB);
        sps_ = std::clamp(sps_ + wB * e * spsNom_, spsNom_ * 0.992, spsNom_ * 1.008);
        t_ += sps_ * 0.5 + wA * e * spsNom_ * 0.5;
        // carrier (BPSK, QPSK)
        const float I = a.real() / agc;
        const float Q = (mod == Oqpsk ? midQ : a.imag()) / agc;   // OQPSK: the Q rail is half a symbol away from I
        if (mod == Fsk) { const float snrAbs = std::fabs(I); meanAbs_ += 0.003f * (snrAbs - meanAbs_); varAbs_ += 0.003f * ((snrAbs - meanAbs_) * (snrAbs - meanAbs_) - varAbs_); snrDb = 10.f * (float)std::log10(std::max(1e-3f, meanAbs_ * meanAbs_ / std::max(1e-6f, 2 * varAbs_))); if (cons.size() < 256) cons.emplace_back(I, 0.f); else { cons[consPos] = {I, 0.f}; consPos = (consPos + 1) % 256; } sink(I, 0.f); return; }
        if (mod != Pm) {
            const float ec = mod == Bpsk ? std::clamp((I > 0 ? 1.f : -1.f) * Q, -1.f, 1.f)
                                         : std::clamp((I > 0 ? 1.f : -1.f) * Q - (Q > 0 ? 1.f : -1.f) * I, -1.f, 1.f);
            freq_ += cB_ * ec / spsNom_;
            phase_ += cA_ * ec;
            carrierLock += 0.002f * ((1.f - std::fabs(ec)) - carrierLock);
        }
        turns += 0.002f * (((I > 0) != lastUp_ ? 1.f : 0.f) - turns); lastUp_ = I > 0;
        const float ab = (mod == Qpsk || mod == Oqpsk) ? 0.5f * (std::fabs(I) + std::fabs(Q)) : std::fabs(I);
        meanAbs_ += 0.003f * (ab - meanAbs_);
        varAbs_ += 0.003f * ((ab - meanAbs_) * (ab - meanAbs_) - varAbs_);
        snrDb = 10.f * (float)std::log10(std::max(1e-3f, meanAbs_ * meanAbs_ / std::max(1e-6f, 2 * varAbs_)));
        const bool two = mod == Qpsk || mod == Oqpsk;
        if (cons.size() < 256) cons.emplace_back(I, two ? Q : 0.f);
        else { cons[consPos] = {I, two ? Q : 0.f}; consPos = (consPos + 1) % 256; }
        if (mod == Oqpsk) { if (oqHave_) sink(prevI_, Q); prevI_ = I; oqHave_ = true; }   // I of the last strobe with the Q between the strobes
        else sink(I, Q);
    }
};


} // namespace dect2::sd3
