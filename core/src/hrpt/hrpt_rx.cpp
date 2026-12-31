// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HRPT / AHRPT receiver (see hrpt_rx.h). The demodulator works like the one of wxsat_rx.cpp: it rests while a look at the input now and then
// shows no signal, and works in blocks of eight symbols; the code layers are meteor_proto.h's.
#include "dect2/common/bits.h"
#include "dect2/satweak/satweak_fec.h"
#include "dect2/hrpt/hrpt_rx.h"
#include "dect2/results/results_io.h"
#include "dect2/hrpt/hrpt_tel.h"
#include "dect2/hrpt/hrpt_proto.h"
#include "dect2/meteor/meteor_proto.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <vector>
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fast_sincos.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/strobe_bank.h"

namespace dect2 {

namespace {

using dect2::math::kPi;
constexpr double kPubSec = 0.25;
constexpr int M = 8;                    // symbols in a block of the loops
constexpr size_t kChunk = 1024;         // input samples worked on at a time
constexpr int kAcqLog2 = 15, kAcqN = 1 << kAcqLog2;   // decimated samples of one look (5.5 ms at 6 Msps)
constexpr size_t kLookEvery = 12;       // at rest: one look in so many blocks
constexpr double kRestLine = 16;        // a line this far over the bins around it wakes the demodulator: noise alone gets there once in a few thousand looks
constexpr float kClip = 4;              // in a look no sample counts more than this times the median amplitude
constexpr float kAbsurd = 1e8f;         // no radio gives this
constexpr int kPiece = 2048;            // decimated samples: how finely the start of a signal is found
constexpr double kGiveUp = 0.5;         // s awake without a sync word: rest again
constexpr float kHolds = 0.2f, kGone = 0.1f;   // carrier lock (noise: 0 +- 0.02): above the first the loop follows a signal, below the second there is none
constexpr double kSearchHz = 75000;     // coarse carrier search range (L-band Doppler is up to about +-40 kHz)

double rrcTap(double t, double a) {     // t in symbols
    if (std::fabs(t) < 1e-9) return 1 - a + 4 * a / kPi;
    if (std::fabs(std::fabs(t) - 1 / (4 * a)) < 1e-9)
        return a / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * a)) + (1 - 2 / kPi) * std::cos(kPi / (4 * a)));
    return (std::sin(kPi * t * (1 - a)) + 4 * a * t * std::cos(kPi * t * (1 + a))) / (kPi * t * (1 - 16 * a * a * t * t));
}

typedef float V4f __attribute__((vector_size(16)));

// `count` outputs of a decimating filter, computed only where one is due: x: I and Q in turn, h2: every tap twice, n2 floats (a multiple of 16)
DECT2_SIMD_BODY void decimateRunBody(const float* x, const float* h2, int n2, int step, int count, float* out) {
    for (int o = 0; o < count; o++, x += 2 * step) {
        V4f a = {}, b = {}, c = {}, d = {};
        const auto get = [](const float* f) { V4f r; std::memcpy(&r, f, 16); return r; };
        for (int k = 0; k < n2; k += 16) {
            a += get(x + k) * get(h2 + k); b += get(x + k + 4) * get(h2 + k + 4);
            c += get(x + k + 8) * get(h2 + k + 8); d += get(x + k + 12) * get(h2 + k + 12);
        }
        a += b; c += d; a += c;
        out[2 * o] = a[0] + a[2]; out[2 * o + 1] = a[1] + a[3];
    }
}
DECT2_AVX2_DISPATCH(void, decimateRun, (const float* x, const float* h2, int n2, int step, int count, float* out), (x, h2, n2, step, count, out))

struct Decimator {
    std::vector<float> h2;
    std::vector<cf32> buf;   // the filter's reach before the next output, and what came since
    size_t n = 8;
    int d = 1;
    void init(const std::vector<float>& taps, int dec) {
        d = dec;
        n = (taps.size() + 7) / 8 * 8;
        h2.assign(2 * n, 0.f);
        for (size_t i = 0; i < taps.size(); i++) h2[2 * i] = h2[2 * i + 1] = taps[i];
        clear();
    }
    void clear() { buf.assign(n - 1, cf32(0, 0)); }
    void block(const cf32* x, size_t m, std::vector<cf32>& to) {
        buf.insert(buf.end(), x, x + m);
        if (buf.size() < n) return;
        const size_t out = (buf.size() - n) / (size_t)d + 1, at = to.size();
        to.resize(at + out);
        decimateRun(reinterpret_cast<const float*>(buf.data()), h2.data(), (int)(2 * n), d, (int)out, reinterpret_cast<float*>(to.data() + at));
        buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)std::min(buf.size(), out * (size_t)d));
    }
};

// The energy of n samples; not finite when one of them is not, or is out of all proportion
DECT2_SIMD_BODY double energyOfBody(const float* v, int n) {
    double sum = 0;
    int i = 0;
    for (; i + 64 <= 2 * n; i += 64) {
        V4f a = {}, b = {};
        for (int k = 0; k < 64; k += 8) { V4f x, y; std::memcpy(&x, v + i + k, 16); std::memcpy(&y, v + i + k + 4, 16); a += x * x; b += y * y; }
        a += b;
        sum += (double)((a[0] + a[2]) + (a[1] + a[3]));
    }
    for (; i < 2 * n; i++) sum += (double)v[i] * v[i];
    return sum;
}
DECT2_AVX2_DISPATCH(double, energyOf, (const float* v, int n), (v, n))

// (a + jb) with its size taken off, to the power `mult` (2 or 4)
DECT2_SIMD_BODY void powerLawBody(float* re, float* im, int n, int mult) {
    for (int i = 0; i < n; i++) {
        float a = re[i], b = im[i];
        const float p = a * a + b * b + 1e-30f;
        const float c = (a * a - b * b) / p, s = 2 * a * b / p;
        re[i] = mult == 4 ? c * c - s * s : c; im[i] = mult == 4 ? 2 * c * s : s;
    }
}
DECT2_AVX2_DISPATCH(void, powerLaw, (float* re, float* im, int n, int mult), (re, im, n, mult))

const std::vector<float>& lookWindow() {
    static const std::vector<float> w = [] { std::vector<float> h((size_t)kAcqN); for (int i = 0; i < kAcqN; i++) h[(size_t)i] = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / kAcqN); return h; }();
    return w;
}

// the 8 phase ambiguities on a pair of soft values seen as (I, Q): 4 rotations, mirrored or not
inline void xform(int t, int a, int b, int& oa, int& ob) {
    if (t & 4) b = -b;
    switch (t & 3) {
    case 0: oa = a; ob = b; break;
    case 1: oa = -b; ob = a; break;
    case 2: oa = -a; ob = -b; break;
    default: oa = b; ob = -a; break;
    }
}

constexpr uint64_t kMask60 = (1ull << 60) - 1;
constexpr int kNoaaBits = hrpt::kNoaaWords * 10;
// retries of the variants in automatic: NOAA (retired satellites) once in five
constexpr int kAutoSeq[] = {1, 2, 1, 2, 3};

} // namespace

double hrptSymbolRate(int v) { return v == 2 ? 2.8e6 : v == 3 ? 1.3308e6 : 2.33e6; }

struct HrptReceiver::Impl {
    std::mutex mu;
    std::atomic<bool> resetReq{true}, clearReq{false};
    std::atomic<int> varSet{0};
    double rateSet = 0, offsetSet = 0;
    std::function<void(const std::string&)> log;

    // run settings
    double rate = 0, offset = 0;
    int var = 1, varRunSetting = 0, autoIdx = 0;
    double rs = 2.33e6, alpha = 0.6;
    bool bpsk = false;

    // front end
    dsp::BlockMixer mixer;
    double coarseHz = 0;                 // carrier the mixer takes out, against offset
    int dec = 1;
    double fd = 0, sps = 4;
    Decimator lpf;
    dsp::StrobeBank bank;                // the matched filter, at the instants the clock wants
    std::vector<float> mf;               // the same filter at whole samples, for a look
    std::vector<cf32> in, clean, mixed;  // in: input that waits for a whole chunk
    std::vector<cf32> buf;               // decimated samples the clock has not passed yet, with the filter's reach before them
    double pos = 0, spsEst = 4;          // where in buf the next mid-symbol strobe is; samples a symbol
    double theta = 0, omega = 0;         // the carrier at pos and its step a decimated sample
    double lalpha = 0, lbeta = 0, kp = 0, ki = 0;
    double maxOmega = 0;                 // the look is good to a few ten Hz: the loop may not run off to a false lock
    int64_t wideSyms = 0;                // symbols with the wide carrier loop
    float amp = 0.1f;
    float prevI = 0, prevQ = 0;
    int64_t nSym = 0;
    float lockAvg = 0, varAvg = 1;
    std::vector<float> outI, outQ;       // symbols of a chunk
    // rest: the input is kept, a look every kLookEvery blocks
    bool resting = true;
    std::vector<cf32> hold;              // the input since the block before the last look
    size_t holdLen = 0;                  // when the next look is due
    double wokeSec = 0, syncSec = 0;     // when the demodulator started; when it last had a sync word lock
    bool synced = false;                 // there was a sync word lock since it started
    bool carrierHeld = false;            // the loop has followed a signal since it started
    double heldHz = 0;                   // the carrier when it last did, against offset
    bool allLinesOut = false;            // the last wake gave nothing: the next looks trust no line of the spectrum
    std::atomic<uint64_t> idle{0};       // input samples let go by
    std::vector<cf32> lookBuf;
    std::vector<float> lookRe, lookIm, powRe, powIm, psd;   // lookRe, lookIm end as the power law of the last look's samples
    std::vector<float> specRe, specIm;   // the spectrum of a look
    std::vector<int> lines;              // the bins of it that stand far above their neighbours

    // AHRPT chain
    std::vector<int8_t> pairs;           // soft pairs a, b
    int64_t pairN = 0;                   // pairs since the search started
    uint64_t aw[8] = {};                 // per ambiguity: hard decisions of the last pairs
    std::deque<int64_t> ahits[8];        // per ambiguity: where the sync word was seen in the last frame
    bool searchLock = false;
    int xt = -1;
    hrpt::Viterbi vit;
    hrpt::Depuncture34 depunct;          // MetOp
    int pairPhase = 0;                   // MetOp: which symbol of two comes next (0: the first, rails as sent)
    satweak::CaduRetry retry{0.5};         // second chance for failed frames: passes earned a frame
    int64_t vitBits = 0;                 // decoder output bits since its reset
    uint32_t sr = 0;
    int64_t bitCount = 0;
    bool inFrame = false, inv = false, frameLock = false;
    int frameBits = 0, misses = 0;
    uint8_t frame[meteor::kCodedBytes];
    int64_t sinceFrame = 0;
    bool dropSearch = false;
    int badRun = 0;
    double lastGoodSec = -1e9, lastAsmSec = -1e9, varStartSec = 0, lockLostSec = 0;
    meteor::PacketDemux demux[64];

    // NOAA chain: Manchester chips, 60-bit sync search in both pairings, 11090 words a frame
    float prevChip = 0;
    int64_t chipN = 0;
    uint64_t nsr[2] = {0, 0};
    bool noaaLock = false, nInv = false;
    int nPhase = 0, nBits = 0, nMiss = 0;
    std::vector<uint16_t> nWords;
    int nAcc = 0;                        // bits of the word being collected

    // picture
    HrptImage img;
    bool imgLoad = false;
    std::shared_ptr<const HrptImage> imgIn;
    bool imgDirty = false;
    uint64_t imgId = 0;
    bool haveLine = false;
    uint32_t lastMs = 0;
    int lastIdx = 0;

    // telemetry
    HrptTelemetry tel, pub;
    uint64_t seq = 0;
    int64_t nIn = 0;
    double nextReport = 0, power = 0;
    int64_t nPower = 0;
    std::vector<std::pair<float, float>> constel;
    size_t constelPos = 0;

    double nowSec() const { return rate > 0 ? (double)nIn / rate : 0; }
    void say(const std::string& s) { if (log) log("HRPT: " + s); }
    bool locked() const { return bpsk ? noaaLock : searchLock; }

    void setVar(int v) {
        var = v;
        rs = hrptSymbolRate(v);
        bpsk = v == 3;
        alpha = bpsk ? 1.0 : 0.6;
    }

    void initDemod() {
        if (rate <= 0) return;
        dec = std::max(1, (int)std::floor(rate / (4 * rs)));
        fd = rate / dec;
        sps = fd / rs;
        const double bw1 = rs * (1 + alpha) / 2;
        const double df = std::max(fd - 2 * bw1, 0.2 * fd);
        int n = 2 * (int)std::ceil(3.5 * rate / df / 2) + 1;
        n = std::clamp(n, 9, 401);
        std::vector<float> h((size_t)n);
        double sum = 0;
        const double fc = (fd / 2) / rate;
        for (int i = 0; i < n; i++) {
            const double t = i - (n - 1) / 2.0;
            const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
            const double s = std::fabs(t) < 1e-9 ? 2 * fc : std::sin(2 * kPi * fc * t) / (kPi * t);
            h[(size_t)i] = (float)(s * w); sum += s * w;
        }
        for (auto& v : h) v = (float)(v / sum);
        if (dec == 1) h.assign(1, 1.f);
        lpf.init(h, dec);
        const int half = ((int)std::ceil(4 * sps) + 1) / 2 * 2;
        bank.design(half, [&](double t) { return std::fabs(t) < half ? rrcTap(t / sps, alpha) : 0.0; });
        mf.resize((size_t)bank.len);
        for (int k = 0; k < bank.len; k++) mf[(size_t)k] = bank.h2[(size_t)(2 * k)];
        amp = 0; lockAvg = 0; varAvg = 1;
        kp = 0.02; ki = 2e-5;
        maxOmega = 2 * kPi * 3000 / fd;
        wideSyms = (int64_t)(rs * 0.002) / M * M;
        in.clear();
        rest();
        resetChain();
    }

    void loopGains(double bn) {
        const double z = 0.707, th = bn / (z + 1 / (4 * z)), d = 1 + 2 * z * th + th * th;
        lalpha = 4 * z * th / d; lbeta = 4 * th * th / d;
    }

    void resetChain() {
        resetSearch(); searchLock = false; xt = -1;
        vit.reset();
        sr = 0; bitCount = 0; inFrame = false; frameLock = false; frameBits = 0; misses = 0; sinceFrame = 0; dropSearch = false; badRun = 0;
        for (auto& d : demux) d.reset();
        prevChip = 0; chipN = 0; nsr[0] = nsr[1] = 0; noaaLock = false; nMiss = 0; nBits = 0; nAcc = 0;
        nWords.assign((size_t)hrpt::kNoaaWords, 0);
    }

    void resetState() {
        { std::lock_guard<std::mutex> lk(mu); rate = rateSet; offset = offsetSet; }
        varRunSetting = varSet.load();
        autoIdx = 0; allLinesOut = false;
        setVar(varRunSetting ? varRunSetting : kAutoSeq[0]);
        initDemod();
        varStartSec = nowSec(); lastGoodSec = -1e9; lastAsmSec = -1e9;
        tel.varSetting = varRunSetting;
        if (rate > 0 && sps < 1.5) say("the sample rate is low for this signal: use 6 Msps or more");
    }

    void newImage() {
        img = HrptImage();
        img.id = ++imgId;
        haveLine = false; lastIdx = 0;
        imgDirty = true;
    }

    // --- rest: is there a signal? ---
    // QPSK has a line at four times its carrier in the fourth power, BPSK at twice in the square. The samples of a look go through the matched
    // filter first: the power law loses with the noise of the whole band otherwise.
    size_t blockIn() const { return (size_t)kAcqN * (size_t)dec; }   // input samples of a look
    size_t room() const { return resting ? holdLen - hold.size() : kChunk - in.size(); }   // samples until the next look or chunk
    void tune() { mixer.set(-2 * kPi * (offset + coarseHz) / rate); }

    void rest() {
        resting = true;
        coarseHz = 0; omega = 0;
        hold.assign(in.begin(), in.end()); in.clear();
        hold.reserve((kLookEvery + 1) * blockIn());
        holdLen = blockIn();
        resetChain();
    }

    // the input mixed and decimated, onto the end of `to`
    void front(const cf32* x, size_t n, std::vector<cf32>& to) {
        if (dec == 1) { const size_t at = to.size(); to.resize(at + n); mixer.mix(x, n, to.data() + at); return; }
        mixed.resize(n);
        mixer.mix(x, n, mixed.data());
        lpf.block(mixed.data(), n, to);
    }

    // One look at a block of input. True when there is a line; hz: the carrier it belongs to, against offset
    bool look(const cf32* x, double& hz) {
        constexpr int N = kAcqN, kEdge = 3;
        const std::vector<float>& win = lookWindow();
        coarseHz = 0; tune(); mixer.ph = 0; lpf.clear(); lookBuf.clear();
        for (size_t i = 0, n = blockIn(); i < n; i += kChunk) front(x + i, std::min(kChunk, n - i), lookBuf);
        lookBuf.resize((size_t)N);
        const size_t reach = mf.size() - 1;
        lookRe.assign((size_t)N + reach, 0.f); lookIm.assign((size_t)N + reach, 0.f);
        powRe.resize((size_t)N); powIm.resize((size_t)N); psd.resize((size_t)N);
        // impulses: no sample counts more than a few times the median, or one would hide the signal from the carrier search below
        int probes = 0;
        for (int i = 0; i < N; i += 8) psd[(size_t)probes++] = std::norm(lookBuf[(size_t)i]);
        std::nth_element(psd.begin(), psd.begin() + probes / 2, psd.begin() + probes);
        const float most = kClip * kClip * psd[(size_t)probes / 2];
        float* re = &lookRe[reach / 2]; float* im = &lookIm[reach / 2];
        for (int i = 0; i < N; i++) {
            const cf32 c = lookBuf[(size_t)i];
            const float p = std::norm(c), g = p > most ? std::sqrt(most / p) : 1.f;
            re[i] = c.real() * g; im[i] = c.imag() * g;
        }
        // Lines in the spectrum itself: a steady carrier has to go, for its power law is a line too. But a signal has lines of its own (NOAA
        // sends runs of equal words, and has a residual carrier) which hold much of what the look is after. So nothing is taken out at first,
        // then only the line that explains what was found (nothing found: the strongest), then all of them.
        for (int i = 0; i < N; i++) { powRe[(size_t)i] = re[i] * win[(size_t)i]; powIm[(size_t)i] = im[i] * win[(size_t)i]; }
        spectrum();
        const int top = findLines();
        if (!lines.empty()) { specRe = powRe; specIm = powIm; }
        const int mult = bpsk ? 2 : 4;
        const auto apart = [](int k) { k = (k % N + N) % N; return std::min(k, N - k); };
        const auto explains = [&](int k) { return apart(mult * k - (int)std::lround(lineBins)) <= mult; };
        for (int round = allLinesOut && !lines.empty() ? 2 : 0;; round++) {
            if (round > 0) {
                const bool had = linePeak >= kRestLine;
                const auto goes = [&](int k) { return round == 2 || (had ? explains(k) : apart(k - top) <= kEdge); };
                for (int k : lines) if (goes(k)) for (int e = -kEdge; e <= kEdge; e++) specRe[(size_t)((k + e + N) % N)] = specIm[(size_t)((k + e + N) % N)] = 0;
                lines.erase(std::remove_if(lines.begin(), lines.end(), goes), lines.end());
                powRe = specRe; powIm = specIm;
                fftSplit(powRe.data(), powIm.data(), kAcqLog2, true);
                std::copy(powRe.begin(), powRe.end(), re); std::copy(powIm.begin(), powIm.end(), im);
            }
            powerLine(re, im, mult);
            const bool found = linePeak >= kRestLine;
            if (lines.empty() || (found && std::none_of(lines.begin(), lines.end(), explains))) { hz = lineBins * fd / N / mult; return found; }
        }
    }

    // The bins of a look's spectrum far above the level around them (a signal is flat over so few bins otherwise), to `lines`. Returns the strongest.
    int findLines() {
        constexpr int N = kAcqN, kBand = 64, kBands = N / kBand;
        double band[kBands];
        for (int b = 0; b < kBands; b++) { double t = 0; for (int k = 0; k < kBand; k++) t += std::min(psd[(size_t)(b * kBand + k)], 1e30f); band[b] = t / kBand; }
        lines.clear();
        int top = 0;
        for (int b = 0; b < kBands; b++) {
            const double level = std::min(band[(b + kBands - 1) % kBands], band[(b + 1) % kBands]);   // of the quieter neighbour
            for (int k = b * kBand; k < (b + 1) * kBand; k++) if (psd[(size_t)k] > 60 * level) {
                if (lines.empty() || psd[(size_t)k] > psd[(size_t)top]) top = k;
                lines.push_back(k);
            }
        }
        return top;
    }

    // The strongest line of the power law of the samples re, im (inside lookRe, lookIm, which it replaces) behind the matched filter
    void powerLine(float* re, float* im, int mult) {
        constexpr int N = kAcqN, kGuard = 16, kAround = 256;
        const std::vector<float>& win = lookWindow();
        convCorr(lookRe.data(), mf.data(), powRe.data(), 1, N, (int)mf.size());
        convCorr(lookIm.data(), mf.data(), powIm.data(), 1, N, (int)mf.size());
        powerLaw(powRe.data(), powIm.data(), N, mult);
        std::copy(powRe.begin(), powRe.end(), re); std::copy(powIm.begin(), powIm.end(), im);   // for pieces()
        for (int i = 0; i < N; i++) { powRe[(size_t)i] *= win[(size_t)i]; powIm[(size_t)i] *= win[(size_t)i]; }
        spectrum();
        const auto at = [&](int k) { return (double)psd[(size_t)((k + N) % N)]; };
        const int maxBin = (int)std::min(mult * kSearchHz / fd * N, 0.45 * N);
        int best = 0;
        for (int k = -maxBin; k <= maxBin; k++) if (at(k) > at(best)) best = k;
        double around = 0;
        for (int d = kGuard + 1; d <= kAround; d++) around += at(best - d) + at(best + d);
        const double a = at(best - 1), b = at(best), c = at(best + 1), den = 2 * b - a - c;
        lineBins = best + (den > 0 ? 0.5 * (c - a) / den : 0);
        linePeak = b / std::max(1e-30, around / (2 * (kAround - kGuard)));
    }
    void spectrum() {
        fftSplit(powRe.data(), powIm.data(), kAcqLog2, false);
        for (size_t i = 0; i < (size_t)kAcqN; i++) psd[i] = powRe[i] * powRe[i] + powIm[i] * powIm[i];
    }
    double lineBins = 0, linePeak = 0;   // of the last look

    // How much of the line each piece of the last look has: 1 is noise alone
    void pieces(double bins, std::vector<double>& to) const {
        const float* re = &lookRe[(mf.size() - 1) / 2]; const float* im = &lookIm[(mf.size() - 1) / 2];
        const double w = -2 * kPi * bins / kAcqN;
        const cf32 st((float)std::cos(w), (float)std::sin(w));
        for (int p = 0; p < kAcqN; p += kPiece) {
            cf32 rot(1, 0), sum(0, 0);
            for (int i = p; i < p + kPiece; i++) {
                sum += cf32(re[i] * rot.real() - im[i] * rot.imag(), re[i] * rot.imag() + im[i] * rot.real());
                rot = cf32(rot.real() * st.real() - rot.imag() * st.imag(), rot.real() * st.imag() + rot.imag() * st.real());
            }
            to.push_back((double)std::norm(sum) / kPiece);
        }
    }

    // A look at the last block of hold. With a line in it the demodulator starts where the signal began: the blocks before are looked at too,
    // and the line is followed back in pieces, for the loops wander on the noise before it.
    void lookDue() {
        const size_t one = blockIn(), end = hold.size();
        double hz = 0, other = 0;
        if (!look(&hold[end - one], hz)) {
            coarseHz = 0;
            const size_t gone = end - one;   // a signal that began in the last block shows in the next look
            idle += gone;
            hold.erase(hold.begin(), hold.begin() + (std::ptrdiff_t)gone);
            holdLen = kLookEvery * one;
            return;
        }
        const double bins = lineBins;
        size_t first = end - one;
        for (size_t b = 0; b + one < end; b += one) if (look(&hold[b], other) && std::fabs(other - hz) < 0.002 * rs) { first = b; break; }
        size_t from = first - std::min(first, one);
        std::vector<double> has;
        for (size_t b = from; b <= first; b += one) { look(&hold[b], other); pieces(b == first ? lineBins : bins, has); }
        double level = 0, acc = 0, top = 0;
        const size_t inFirst = (size_t)(kAcqN / kPiece);
        for (size_t p = has.size() - inFirst; p < has.size(); p++) level += has[p] / (double)inFirst;
        if (level > 3) {
            size_t start = 0;
            for (size_t p = has.size(); p-- > 0;) { acc += std::min(has[p], level) - (1 + (level - 1) / 4); if (acc > top) { top = acc; start = p; } }
            from += (start > 0 ? start - 1 : 0) * (size_t)kPiece * (size_t)dec;   // a piece early
        }
        coarseHz = hz;
        idle += from;
        wake(from);
    }

    void wake(size_t from) {
        resting = false; wokeSec = nowSec(); synced = false;
        carrierHeld = false; heldHz = coarseHz;
        tune(); mixer.ph = 0; lpf.clear();
        buf.assign((size_t)bank.half, cf32(0, 0));
        spsEst = sps; pos = bank.half + sps / 2;
        theta = omega = 0; amp = 0; prevI = prevQ = 0; nSym = 0; lockAvg = 0; varAvg = 1;
        loopGains(0.01);
        std::vector<cf32> v;
        v.swap(hold);
        size_t i = from;
        for (; i + kChunk <= v.size(); i += kChunk) chunk(&v[i]);
        in.assign(v.begin() + (std::ptrdiff_t)i, v.end());
        v.clear(); hold.swap(v);   // keeps its memory
    }

    // --- samples in ---
    void input(const cf32* x, size_t n) {   // at most room()
        double e = energyOf(reinterpret_cast<const float*>(x), (int)n);
        if (!(e < (double)kAbsurd * kAbsurd)) {   // not a number, or a size no radio gives: counts as nothing
            clean.assign(x, x + n);
            for (auto& c : clean) if (!(std::fabs(c.real()) < kAbsurd && std::fabs(c.imag()) < kAbsurd)) c = cf32(0, 0);
            x = clean.data();
            e = 0;
            for (const auto& c : clean) e += (double)c.real() * c.real() + (double)c.imag() * c.imag();
        }
        power += e;
        nIn += (int64_t)n;
        if (resting) {
            hold.insert(hold.end(), x, x + n);
            if (hold.size() == holdLen) lookDue();
            return;
        }
        if (n == kChunk) chunk(x);
        else {
            in.insert(in.end(), x, x + n);
            if (in.size() < kChunk) return;
            chunk(in.data()); in.clear();
        }
        if (locked()) synced = true;
        else if (synced && lockAvg < kGone) rest();   // the signal is gone: look for it again. With one there the loops go on, only the sync search starts anew
    }

    void chunk(const cf32* x) {
        front(x, kChunk, buf);
        recentre();
        if (amp <= 0 && !firstEstimate()) return;
        const size_t most = (size_t)((double)buf.size() / (sps * 0.99)) + 2 * M;
        if (outI.size() < most) { outI.resize(most); outQ.resize(most); }
#if defined(DECT2_X86_DISPATCH)
        const size_t n = cpuHasAvx2() ? trackAvx2() : trackBody();
#else
        const size_t n = trackBody();
#endif
        holdCarrier();
        const int64_t gone = std::clamp<int64_t>((int64_t)pos - bank.half - 1, 0, (int64_t)buf.size());
        buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)gone);
        pos -= (double)gone;
        for (size_t k = 0; k < n; k += 4) {
            const std::pair<float, float> c{outI[k], bpsk ? 0.f : outQ[k]};
            if (constel.size() < 256) constel.push_back(c); else { constel[constelPos] = c; constelPos = (constelPos + 1) % 256; }
        }
        if (bpsk) for (size_t k = 0; k < n; k++) chip(outI[k]);
        else for (size_t k = 0; k < n; k++) afterSoft(dsp::softBit8(outI[k] * 40), dsp::softBit8(outQ[k] * 40));
    }

    // The clock, the carrier phase and the level from the first symbols, so that the loops start at the right place: one that starts half a
    // symbol or half a decision off may hang there for longer than a frame. False: too few samples yet.
    bool firstEstimate() {
        constexpr int kSyms = 1024, kTry = 8;
        if ((double)buf.size() < pos + (kSyms + 1) * sps + bank.half + 1) return false;
        double most = -1, at = pos;
        for (int t = 0; t < kTry; t++) {
            double e = 0;
            std::complex<double> line(0, 0);
            for (int k = 0; k < kSyms; k++) {
                float re, im;
                bank.at(buf.data(), (int64_t)((pos + (k + (double)t / kTry) * sps) * dsp::StrobeBank::kPhases + 0.5), re, im);
                const float p = re * re + im * im, a = std::sqrt(p);
                std::complex<double> z(re, im);
                z *= z;
                if (!bpsk) z *= z;
                line += z / std::max(1e-30, bpsk ? (double)a : (double)a * p);   // the size of one sample, whatever the power
                e += a;
            }
            if (e <= most) continue;
            most = e;
            at = pos + (double)t / kTry * sps;
            theta = bpsk ? std::arg(line) / 2 : (std::arg(line) + kPi) / 4;   // four points at 45 degrees: their fourth power is -1
            amp = std::max((float)(e / kSyms) * (bpsk ? 1.f : 0.7071f), 1e-9f);
        }
        pos = at;
        return true;
    }

    // On noise the carrier loop wanders, by hundreds of kHz in a second as recentre() follows it: a signal that is gone for a moment would not be
    // found when it comes back. So the carrier stays where the loop last followed a signal.
    void holdCarrier() {
        if (lockAvg > kHolds) { carrierHeld = true; heldHz = carrierHz(); }
        else if (carrierHeld && lockAvg < kGone) { theta = std::remainder(theta, 2 * kPi); omega = 2 * kPi * (heldHz - coarseHz) / fd; }
    }
    double carrierHz() const { return coarseHz + omega * fd / (2 * kPi); }

    // The matched filter comes before the carrier loop: when the loop has moved (Doppler over a pass), its frequency goes to the mixer, and the
    // samples already mixed are turned to match, so that neither the phase nor the filter's band jumps.
    void recentre() {
        if (std::fabs(omega) * sps < 2 * kPi * 0.0005) return;
        const double f = omega, end = (double)buf.size();
        for (size_t k = 0; k < buf.size(); k++) { const double w = f * (end - (double)k); buf[k] *= cf32((float)std::cos(w), (float)std::sin(w)); }
        theta = std::remainder(theta + f * (end - pos), 2 * kPi);
        coarseHz += f * fd / (2 * kPi);
        omega = 0;
        tune();
    }

    // --- symbols ---
    // The strobes of a block are taken with the clock and the carrier known at its start, the loops then get the sum of the block's errors:
    // eight symbols are short against both. Returns the symbols in outI, outQ.
#if defined(DECT2_X86_DISPATCH)
    DECT2_AVX2_TARGET size_t trackAvx2() { return trackBody(); }
#endif
    DECT2_SIMD_MEMBER_BODY size_t trackBody() {
        const double reach = bank.half + 1;
        const cf32* x = buf.data();
        const float useQ = bpsk ? 0.f : 1.f;
        size_t n = 0;
        for (; pos + (M + 1) * spsEst + reach < (double)buf.size(); n += M) {
            float mr[M], mi[M], ar[M + 1], ai[M + 1];   // [0]: the last symbol of the block before
            ar[0] = prevI; ai[0] = prevQ;
            const double hs = spsEst * 0.5, p0 = pos * dsp::StrobeBank::kPhases + 0.5, ps = hs * dsp::StrobeBank::kPhases;
            for (int k = 0; k < M; k++) bank.at2(x, (int64_t)(p0 + 2 * k * ps), (int64_t)(p0 + (2 * k + 1) * ps), &mr[k], &mi[k], &ar[k + 1], &ai[k + 1]);
            static constexpr float kStep[M] = {0, 1, 2, 3, 4, 5, 6, 7};
            const cf32 base = FastSinCos::get().polar(1.f, -theta);
            const float br = base.real(), bi = base.imag(), dw = (float)(-omega * hs);
            const auto turn = [&](float* re, float* im, float first) {
                for (int k = 0; k < M; k++) {
                    const float w = dw * (2 * kStep[k] + first), w2 = w * w;   // at most a few degrees: the series is exact to 1e-7
                    const float c = 1 - w2 * (0.5f - w2 * (1.f / 24)), s = w * (1 - w2 * (1.f / 6 - w2 * (1.f / 120)));
                    const float tr = br * c - bi * s, ti = br * s + bi * c;
                    const float r = re[k] * tr - im[k] * ti, i = re[k] * ti + im[k] * tr;
                    re[k] = r; im[k] = i;
                }
            };
            turn(mr, mi, 0.f); turn(ar + 1, ai + 1, 1.f);
            float* I = &outI[n]; float* Q = &outQ[n];
            float et[M], ec[M], mag[M], lk[M], dv[M];
            const float g = 1 / amp, ge = g * g;
            const auto unit = [](float v) { v = v > 1.f ? 1.f : v; return v < -1.f ? -1.f : v; };
            for (int k = 0; k < M; k++) {
                I[k] = ar[k + 1] * g; Q[k] = ai[k + 1] * g;
                et[k] = unit(((ar[k] - ar[k + 1]) * mr[k] + useQ * (ai[k] - ai[k + 1]) * mi[k]) * ge);
            }
            if (bpsk) for (int k = 0; k < M; k++) {
                const float i = I[k], q = Q[k], a = std::fabs(i);
                ec[k] = unit(i >= 0 ? q : -q); mag[k] = a;
                lk[k] = (i * i - q * q) / (i * i + q * q + 1e-6f); dv[k] = (a - 1) * (a - 1);
            } else for (int k = 0; k < M; k++) {
                const float i = I[k], q = Q[k], a = std::fabs(i), b = std::fabs(q), r2 = i * i + q * q + 1e-6f, d = i * i - q * q, p = i * q;
                ec[k] = unit((i >= 0 ? q : -q) - (q >= 0 ? i : -i)); mag[k] = 0.5f * (a + b);
                lk[k] = (4 * p * p - d * d) / (r2 * r2); dv[k] = 0.5f * ((a - 1) * (a - 1) + (b - 1) * (b - 1));
            }
            for (int k = 0; k < M; k++) mag[k] = mag[k] > 4.f ? 4.f : mag[k];   // an impulse does not take the level away
            const auto sum = [](const float* v) { return ((v[0] + v[4]) + (v[1] + v[5])) + ((v[2] + v[6]) + (v[3] + v[7])); };
            const double es = sum(et), cs = sum(ec);
            amp = std::max(1e-9f, amp + 0.002f * amp * (sum(mag) - M));
            lockAvg += 0.002f * (sum(lk) - M * lockAvg);
            varAvg += 0.002f * (sum(dv) - M * varAvg);
            theta += M * spsEst * omega + lalpha * cs;
            if (theta > 2 * kPi) theta -= 2 * kPi; else if (theta < -2 * kPi) theta += 2 * kPi;
            omega = std::clamp(omega + lbeta * cs / sps, -maxOmega, maxOmega);
            pos += M * spsEst + kp * es * sps;
            spsEst = std::clamp(spsEst + ki * es * sps, sps * 0.995, sps * 1.005);
            prevI = ar[M]; prevQ = ai[M];
            nSym += M;
            if (nSym == wideSyms) loopGains(0.002);   // the narrow carrier loop: MetOp AHRPT needs it near its threshold
        }
        return n;
    }

    // ------------------------------------------------------------ NOAA: Manchester chips
    void chip(float s) {
        const float d = prevChip - s;       // first chip minus second: positive is a one in one polarity
        prevChip = s;
        const int p = (int)(chipN & 1);
        chipN++;
        if (noaaLock) {
            if (p != nPhase) return;
            noaaBit((d > 0) != nInv);
            return;
        }
        uint64_t& r = nsr[p];
        r = (r << 1 | (d > 0 ? 1u : 0u)) & kMask60;
        const int e = ::dect2::bits::popcount((uint64_t)(r ^ hrpt::noaaSync60()));
        if (e > 5 && 60 - e > 5) return;
        nInv = 60 - e < e; nPhase = p; noaaLock = true; nMiss = 0;
        nBits = 0; nAcc = 0;
        std::fill(nWords.begin(), nWords.end(), 0);
        const uint64_t v = nInv ? (~r & kMask60) : r;
        for (int i = 59; i >= 0; i--) noaaBit(v >> i & 1);
        tel.asmHits++; tel.rotation = (nInv ? 1 : 0) + 2 * nPhase; lastAsmSec = nowSec();
        say(std::string("sync words found (polarity ") + (nInv ? "inverted" : "normal") + ", Manchester phase " + std::to_string(nPhase) + ")");
    }

    void noaaBit(bool b) {
        uint16_t& w = nWords[(size_t)(nBits / 10)];
        w = (uint16_t)(w << 1 | (b ? 1 : 0));
        if (++nBits < kNoaaBits) return;
        nBits = 0;
        gotNoaaFrame();
    }

    void gotNoaaFrame() {
        hrpt::Line L;
        if (!hrpt::decodeNoaaFrame(nWords.data(), L)) {
            tel.blocksBad++;
            if (++nMiss > 3) { noaaLock = false; nsr[0] = nsr[1] = 0; say("frame sync lost"); }
            std::fill(nWords.begin(), nWords.end(), 0);
            return;
        }
        nMiss = 0;
        tel.blocksOk++; tel.asmHits++; tel.apidPackets[2]++;
        lastGoodSec = nowSec(); lastAsmSec = lastGoodSec;
        placeLine(L);
        std::fill(nWords.begin(), nWords.end(), 0);
    }

    // ------------------------------------------------------------ AHRPT bit chain
    void afterSoft(int8_t a, int8_t b) {
        if (dropSearch) {   // set from frameBit() (it may run inside the replay of lockAmbiguity(), which walks the pair buffer)
            dropSearch = false;
            if (searchLock) { searchLock = false; frameLock = false; resetSearch(); tel.rotation = -1; say("no sync word: searching the ambiguity again"); }
        }
        if (searchLock) {
            lockedPair(a, b);
            return;
        }
        pairs.push_back(a); pairs.push_back(b);
        const int64_t i = pairN++;
        const int64_t need = 8192 * 2 + 64;
        if ((int64_t)pairs.size() / 2 > 2 * need) pairs.erase(pairs.begin(), pairs.begin() + (std::ptrdiff_t)(pairs.size() - (size_t)need * 2));
        if (var != 1) ambiguityStep(a, b, i);
        else if ((pairN & 8191) == 2048) probeMetop();
    }

    void lockedPair(int8_t a, int8_t b) {
        int oa, ob;
        xform(xt, a, b, oa, ob);
        if (var != 1) { vitPush(oa, ob); return; }
        int x, y;
        const int first = pairPhase ? ob : oa, second = pairPhase ? oa : ob;
        if (depunct.push(first, x, y)) vitPush(x, y);
        if (depunct.push(second, x, y)) vitPush(x, y);
        pairPhase ^= 1;
    }

    // MetOp's punctured code leaves too little of the sync word to find it among the symbols. Instead each way the symbols can lie (four
    // turns or mirrorings of the constellation - the other four only invert the data, which the sync word shows - and which symbol of two
    // is the first) is decoded over a short piece and the decoded bits are encoded again: the right way agrees with what came far better.
    static constexpr int kProbePairs = 1536;
    static int probeTurn(int h) { static const int t[4] = {0, 1, 4, 5}; return t[h >> 1]; }
    float probe(int h, size_t from, int64_t base) const {
        const int t = probeTurn(h);
        size_t k = from;
        if (((base + (int64_t)k) & 1) != (h & 1)) k++;
        hrpt::Viterbi v;
        hrpt::Depuncture34 d;
        std::vector<std::pair<int8_t, int8_t>> steps;
        steps.reserve(kProbePairs * 2);
        const size_t np = pairs.size() / 2;
        for (int phase = 0; k < np; k++, phase ^= 1) {
            int oa, ob, x, y;
            xform(t, pairs[k * 2], pairs[k * 2 + 1], oa, ob);
            for (int s : {phase ? ob : oa, phase ? oa : ob})
                if (d.push(s, x, y)) { v.push(x, y); steps.push_back({(int8_t)x, (int8_t)y}); }
        }
        v.flush();
        const std::vector<uint8_t>& bits = v.out();
        int64_t agree = 0, total = 0;
        unsigned sr = 0;
        for (size_t i = 0; i < bits.size() && i < steps.size(); i++) {
            sr = (sr << 1 | bits[i]) & 0x7F;
            if (i < 32 || i + 32 > bits.size()) continue;
            agree += steps[i].first * (::dect2::bits::popcount((uint32_t)(sr & 0x4F)) & 1 ? 1 : -1);
            agree += steps[i].second * (::dect2::bits::popcount((uint32_t)(sr & 0x6D)) & 1 ? 1 : -1);
            total += std::abs((int)steps[i].first) + std::abs((int)steps[i].second);
        }
        return total > 0 ? (float)((double)agree / (double)total) : 0.f;
    }
    void probeMetop() {
        const size_t np = pairs.size() / 2;
        if (np < (size_t)kProbePairs) return;
        const int64_t base = pairN - (int64_t)np;
        float score[8], sum = 0;
        int best = 0;
        for (int h = 0; h < 8; h++) {
            score[h] = probe(h, np - kProbePairs, base);
            sum += score[h];
            if (score[h] > score[best]) best = h;
        }
        if (score[best] - (sum - score[best]) / 7.f < 0.035f) return;   // noise: all eight alike
        searchLock = true; xt = probeTurn(best); sinceFrame = 0; dropSearch = false; badRun = 0;
        tel.rotation = xt;
        lastAsmSec = nowSec();
        vit.reset(); retry.reset(); vitBits = 0; depunct.reset(); pairPhase = 0;
        sr = 0; inFrame = false; frameLock = false;
        size_t k = 0;
        if (((base + (int64_t)k) & 1) != (best & 1)) k++;
        for (; k < np; k++) lockedPair(pairs[k * 2], pairs[k * 2 + 1]);
        resetSearch();
        say("code found (MetOp AHRPT, ambiguity " + std::to_string(xt) + ")");
    }

    // The encoded sync word in the hard decisions, per ambiguity; two hits a frame apart settle it, then the Viterbi decoder takes over.
    // 3.9: one step per pair (a shift register and the recent hits per ambiguity) instead of rescanning the whole buffer every 4096 pairs:
    // the same hits, found at the second one instead of up to 4096 pairs later, for about a tenth of the work.
    void ambiguityStep(int a, int b, int64_t i) {
        static const uint64_t pat = meteor::encodedAsm();
        const uint64_t mask = (1ull << 52) - 1;
        for (int t = 0; t < 8; t++) {
            int oa, ob;
            xform(t, a, b, oa, ob);
            aw[t] = aw[t] << 2 | (uint64_t)(oa > 0) << 1 | (uint64_t)(ob > 0);
            if (i < 31 || ::dect2::bits::popcount((uint64_t)((aw[t] ^ pat) & mask)) > 7) continue;
            std::deque<int64_t>& h = ahits[t];
            while (!h.empty() && h.front() < i - 8192) h.pop_front();
            const bool pair = !h.empty() && h.front() == i - 8192;
            h.push_back(i);
            if (pair) { lockAmbiguity(t, i); return; }
        }
    }

    void resetSearch() {
        pairs.clear(); pairN = 0;
        for (int t = 0; t < 8; t++) { aw[t] = 0; ahits[t].clear(); }
    }

    void lockAmbiguity(int t, int64_t at) {
        searchLock = true; xt = t; sinceFrame = 0; dropSearch = false; badRun = 0;
        tel.rotation = t;
        lastAsmSec = nowSec();
        vit.reset(); retry.reset(); vitBits = 0; depunct.reset(); pairPhase = 0;
        sr = 0; inFrame = false; frameLock = false;
        const int np = (int)(pairs.size() / 2);
        const int64_t base = pairN - np;   // the pair index of pairs[0]
        const int from = (int)std::max<int64_t>(0, at - 31 - 8192 - 40 - base);
        for (int k = from; k < np; k++) {
            int oa, ob;
            xform(xt, pairs[(size_t)k * 2], pairs[(size_t)k * 2 + 1], oa, ob);
            vitPush(oa, ob);
        }
        resetSearch();
        say(std::string("sync word found (") + hrptVarName(var) + ", ambiguity " + std::to_string(t) + ")");
    }

    void vitPush(int a, int b) {
        vit.push(a, b);
        retry.push(a, b);
        auto& o = vit.out();
        if (o.empty()) return;
        const uint8_t* bits = o.data();
        for (size_t left = o.size(); left > 0;) {
            if (inFrame && left >= 8 && (frameBits & 7) == 0) { frameByte(bits); bits += 8; left -= 8; }
            else { frameBit(*bits++); left--; }
        }
        o.clear();
    }

    void frameByte(const uint8_t* b) {   // eight frameBit() inside a frame
        uint32_t v = 0;
        for (int k = 0; k < 8; k++) v = v << 1 | b[k];
        sr = sr << 8 | v;
        sinceFrame += 8; vitBits += 8;
        frame[frameBits >> 3] = (uint8_t)(v ^ (inv ? 0xFFu : 0u));
        frameBits += 8;
        if (frameBits == meteor::kCodedBytes * 8) { inFrame = false; gotFrame(); sinceFrame = 0; }
    }

    void frameBit(uint8_t bit) {
        sr = sr << 1 | bit;
        sinceFrame++;
        vitBits++;
        if (inFrame) {
            const uint8_t v = (uint8_t)(bit ^ (inv ? 1 : 0));
            uint8_t& by = frame[frameBits >> 3];
            by = (uint8_t)(by << 1 | v);
            if (++frameBits == meteor::kCodedBytes * 8) { inFrame = false; gotFrame(); sinceFrame = 0; }
            return;
        }
        const int e = ::dect2::bits::popcount((uint32_t)(sr ^ meteor::kAsm)), ei = ::dect2::bits::popcount((uint32_t)(~sr ^ meteor::kAsm));
        if (frameLock) {
            if (sinceFrame < 32) return;
            if (std::min(e, ei) <= 10) misses = 0; else misses++;
            if (misses > 4) { frameLock = false; dropSearch = true; say("frame sync lost"); }
            else { if (std::min(e, ei) <= 10) inv = ei < e; startFrame(); tel.asmHits++; lastAsmSec = nowSec(); return; }
        }
        if (e <= 3 || ei <= 3) { inv = ei < e; startFrame(); frameLock = true; misses = 0; tel.asmHits++; lastAsmSec = nowSec(); }
        // no sync word for three frames since the ambiguity was settled (a cycle slip of the carrier loop turns the constellation): search the
        // ambiguity again at once instead of after 3 s of no frames (3.9: one slip lost the rest of a short pass)
        else if (!frameLock && sinceFrame > 3 * (meteor::kCodedBytes * 8 + 32)) dropSearch = true;
    }

    void startFrame() { inFrame = true; frameBits = 0; std::memset(frame, 0, sizeof frame); }

    void gotFrame() {
        uint8_t v[meteor::kVcduBytes];
        const int e = retry.decode(frame, v, true, vitBits, inv, false);
        if (e < 0) {
            tel.blocksBad++;
            // a codeword that corrects shows the lock is right and the signal only weak
            if (retry.goodWords() > 0) badRun = 0;
            else if (++badRun >= 3) dropSearch = true;   // three in a row: a lock taken while the loops settled, or one that slipped since (as Meteor)
            return;
        }
        badRun = 0;
        tel.blocksOk++; tel.rsCorrected += (uint64_t)e;
        lastGoodSec = nowSec();
        meteor::Vcdu vc;
        if (!meteor::parseVcdu(v, vc)) return;
        tel.vcdus++; tel.scid = vc.scid; tel.vcid = vc.vcid; tel.vcduCounter = vc.counter;
        tel.vcidFrames[vc.vcid & 63]++;
        meteor::PacketDemux& d = demux[vc.vcid & 63];
        if (!d.onPacket) d.onPacket = [this](const meteor::Packet& p) { packet(p); };
        const uint64_t lost0 = d.dropped;
        d.push(vc);
        tel.packetsLost += d.dropped - lost0;
    }

    void packet(const meteor::Packet& p) {
        tel.packets++;
        if (p.apid == hrpt::kApid3a || p.apid == hrpt::kApid3b) {
            tel.apidPackets[p.apid == hrpt::kApid3a ? 0 : 1]++;
            hrpt::Line L;
            if (var == 1 && hrpt::decodeAvhrrPacket(p.data, L)) placeLine(L);
        } else tel.apidPackets[3]++;
    }

    // --- the picture: a line's place from its on-board time (six lines a second), so lost packets leave gaps ---
    void placeLine(const hrpt::Line& L) {
        int idx = 0;
        if (haveLine) {
            double d = (double)L.ms - (double)lastMs;
            if (d < -43200000.0) d += 86400000.0;
            const long n = std::lround(d / hrpt::kLineMs);
            if (n < 0) return;
            idx = n > 20000 ? lastIdx + 1 : lastIdx + (int)n;
        }
        haveLine = true; lastMs = L.ms; lastIdx = idx;
        tel.lines++; tel.onboardMs = L.ms;
        if (idx >= kHrptMaxLines) return;
        auto ln = std::make_shared<HrptLine>();
        ln->idx = idx; ln->ms = L.ms;
        ln->px.resize(L.px.size());
        for (size_t i = 0; i < L.px.size(); i++) ln->px[i] = (uint8_t)(L.px[i] >> 2);
        if ((int)img.line.size() <= idx) img.line.resize((size_t)idx + 1);
        img.line[(size_t)idx] = ln;
        img.lines = std::max(img.lines, idx + 1);
        imgDirty = true;
    }

    // --- supervision: lost lock, automatic variant ---
    void supervise() {
        const double now = nowSec();
        if (!bpsk && searchLock && now - std::max(lastGoodSec, lastAsmSec) > 3) {
            searchLock = false; frameLock = false; resetSearch(); tel.rotation = -1;
            say("no frames: searching again");
        }
        if (bpsk && noaaLock && now - lastGoodSec > 3 && now - lastAsmSec > 3) { noaaLock = false; nsr[0] = nsr[1] = 0; tel.rotation = -1; }
        const double since = now - std::max(lastGoodSec, varStartSec);
        if (locked()) syncSec = now;
        if (!resting && !locked() && now - std::max(syncSec, wokeSec) > kGiveUp) {   // the line was not one of ours, or the signal went before a sync word
            if (!synced) allLinesOut = !allLinesOut;
            rest();
        }
        if (varRunSetting == 0 && !locked() && since > (bpsk ? 4 : 8) && now - lockLostSec > 2) {
            lockLostSec = now;
            autoIdx = (autoIdx + 1) % (int)(sizeof kAutoSeq / sizeof kAutoSeq[0]); setVar(kAutoSeq[autoIdx]);
            initDemod();
            varStartSec = now;
        }
    }

    void report() {
        supervise();
        const double now = nowSec();
        tel.seq = ++seq;
        tel.variant = var; tel.varSetting = varRunSetting;
        tel.symbolRate = rs; tel.inputRate = rate; tel.timeSec = now;
        tel.cfoHz = carrierHz();
        tel.clockPpm = (sps / spsEst - 1) * 1e6;
        tel.carrierLock = std::clamp(lockAvg, 0.f, 1.f);
        tel.snrDb = (float)(10 * std::log10(1.0 / std::max(1e-4f, varAvg)));
        tel.levelDb = nPower ? (float)(10 * std::log10(std::max(1e-20, power / (double)nPower))) : -200.f;
        power = 0; nPower = 0;
        tel.frameLock = bpsk ? noaaLock : frameLock;
        const bool good = now - lastGoodSec < 2;
        tel.state = good ? 3 : tel.frameLock ? 2 : !resting && tel.carrierLock > 0.5f ? 1 : 0;
        tel.dataValid = good;
        tel.constellation = constel;
        if (imgDirty) { tel.image = std::make_shared<const HrptImage>(img); tel.imageSeq++; imgDirty = false; }
        std::lock_guard<std::mutex> lk(mu);
        pub = tel;
    }

};

HrptReceiver::HrptReceiver() : p_(std::make_unique<Impl>()) {}
HrptReceiver::~HrptReceiver() = default;

void HrptReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void HrptReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
void HrptReceiver::setVariant(int v) { v = std::clamp(v, 0, 3); if (p_->varSet.exchange(v) != v) p_->resetReq = true; }
int HrptReceiver::variant() const { return p_->varSet.load(); }
bool HrptReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= hrptTuning().minSampleRate - 1; }
void HrptReceiver::reset() { p_->resetReq = true; }
uint64_t HrptReceiver::idleInputSamples() const { return p_->idle; }
void HrptReceiver::clearImage() {
    { std::lock_guard<std::mutex> lk(p_->mu); p_->imgLoad = false; p_->imgIn.reset(); p_->pub.image.reset(); p_->pub.imageSeq++; p_->pub.seq++; }
    p_->clearReq = true;
}
void HrptReceiver::clearResults() { clearImage(); }
std::string HrptReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return results::pack(p_->pub.image);
}
bool HrptReceiver::loadResults(const std::string& blob) {
    std::shared_ptr<const HrptImage> im;
    if (!results::unpack(blob, im)) return false;
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->pub.image = im; p_->pub.imageSeq++; p_->pub.seq++;
    p_->imgIn = std::move(im); p_->imgLoad = p_->imgIn != nullptr;
    return true;
}

void HrptReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    if (m.clearReq.exchange(false)) m.newImage();
    {
        std::lock_guard<std::mutex> lk(m.mu);
        if (m.imgLoad) { m.img = *m.imgIn; m.imgId = std::max(m.imgId, m.img.id); m.imgIn.reset(); m.imgLoad = false; m.imgDirty = true; }
    }
    if (m.rate < hrptTuning().minSampleRate - 1 || n == 0) {
        if (m.rate > 0) { m.nIn += (int64_t)n; if ((double)m.nIn >= m.nextReport) { m.nextReport += kPubSec * m.rate; m.report(); } }
        return;
    }
    // pieces that end where a report, a look or a chunk is due: the caller's block sizes change nothing
    size_t i = 0;
    while (i < n) {
        const double due = std::ceil(m.nextReport - (double)m.nIn);
        const size_t L = std::min({n - i, m.room(), (size_t)std::max(1.0, due)});
        m.input(x + i, L);
        i += L;
        if ((double)m.nIn >= m.nextReport) { m.nextReport += kPubSec * m.rate; m.report(); }
    }
    m.nPower += (int64_t)n;
}

bool HrptReceiver::telemetry(HrptTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}

void HrptReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

ModeTuning hrptTuning() {
    ModeTuning t;
    t.stdMode = 66; t.id = "hrpt"; t.name = "HRPT / AHRPT";
    t.minMhz = 1690; t.maxMhz = 1710; t.defMhz = 1701.3;
    t.sampleRate = 6e6; t.basebandHz = 0; t.bandwidthMhz = 4.5;
    t.minSampleRate = 4e6;
    t.tuneOffsetHz = 0;
    return t;
}

const HrptPreset* hrptPresets(int& count) {
    static const HrptPreset p[] = {
        {"1701.300 MetOp-B / MetOp-C AHRPT", 1701.3, 1},
        {"1701.400 FY-3 AHRPT (check the satellite)", 1701.4, 2},
        {"1698.000 NOAA-19 HRPT (retired)", 1698.0, 3},
        {"1702.500 NOAA-15 HRPT (retired)", 1702.5, 3},
        {"1707.000 NOAA-18 HRPT (retired)", 1707.0, 3}};
    count = (int)(sizeof p / sizeof p[0]);
    return p;
}

} // namespace dect2
