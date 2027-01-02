// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES HRIT receiver (goes_rx.h).
#include "dect2/common/bits.h"
#include "dect2/satweak/satweak_fec.h"
#include "dect2/goes/goes_rx.h"
#include "goes_look.h"
#include "dect2/dsp/rrc.h"
#include "dect2/results/results_io.h"
#include "dect2/goes/goes_proto.h"
#include "dect2/goes/goes_tel.h"
#include "dect2/meteor/meteor_proto.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/fast_sincos.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/dsp/viterbi27_block.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <deque>
#include <mutex>
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr double kRolloff = 0.5;
constexpr double kGoesSymbolRate = 927000.0;
constexpr int kFrameSyms = 2 * 8 * meteor::kCaduBytes;    // 16384 code symbols a frame
constexpr int kSyncFrames = 3;                             // frames the sync search looks over

using dect2::dsp::rrc;

// What the clock and the carrier loop know, and the slow averages beside them
struct Loops {
    // timing
    double sps = 0;                       // samples a symbol, nominal
    double pos = 0, spsEst = 0;           // the next symbol in the samples waiting, and the clock's own samples a symbol
    float prevRe = 0, prevIm = 0;         // the last symbol, for Gardner's error
    float agc = 1;
    double tAlpha = 0, tBeta = 0;
    // carrier
    double cPhase = 0, cFreq = 0, cAlpha = 0, cBeta = 0;
    float lockM = 0, meanAbs = 0.5f, meanIm2 = 0.1f, meanErr2 = 0.1f;
};
enum Keying { Bpsk, Qpsk, Oqpsk };

// Two damaged or suddenly strong samples do not throw the loops off: the errors of a signal in its noise stay below these. Not a number: the lower one
constexpr float kMostTiming = 8, kMostCarrier = 4;
DECT2_SIMD_BODY float within(float v, float most) { v = v > -most ? v : -most; return v < most ? v : most; }
template<int N> DECT2_SIMD_BODY float sum(const float* v) {   // N: 8 or 1. In lanes: they vectorise
    if constexpr (N == 1) return v[0];
    else {
        float s[4];
        for (int k = 0; k < 4; k++) s[k] = v[k] + v[k + 4];
        return (s[0] + s[1]) + (s[2] + s[3]);
    }
}

// The loops over N symbols whose strobes were taken: m half a symbol before a (m[N]: behind the last one), not yet turned by the carrier
template<int N, Keying K> DECT2_SIMD_BODY void loopSymbols(Loops& l, float* mr, float* mi, float* ar, float* ai, float* I, float* Q) {
    float pw[N];
    for (int k = 0; k < N; k++) pw[k] = ar[k] * ar[k] + ai[k] * ai[k];
    // An impulse far above the signal: the gain falls at once. The loops would swing on errors that large, summed over the block
    const float g = 1.f / std::sqrt(std::max(std::max(1e-12f, l.agc), sum<N>(pw) * (1.f / (3 * N))));
    for (int k = 0; k < N; k++) { ar[k] *= g; ai[k] *= g; }
    for (int k = 0; k < N; k++) { mr[k] *= g; mi[k] *= g; }
    mr[N] *= g; mi[N] *= g;
    // the carrier at each symbol
    float cr[N], ci[N];
    const FastSinCos& sc = FastSinCos::get();
    const cf32 base = sc.polar(1.f, -l.cPhase);
    cr[0] = base.real(); ci[0] = base.imag();
    for (int have = 1; have < N; have *= 2) {
        const cf32 s = sc.polar(1.f, -l.cFreq * have);
        const float sr = s.real(), si = s.imag();
        for (int k = 0; k < have; k++) { cr[have + k] = cr[k] * sr - ci[k] * si; ci[have + k] = cr[k] * si + ci[k] * sr; }
    }
    float et[N], ec[N], lock[N], ab[N], var[N], pr[N + 1], pi[N + 1];
    pr[0] = l.prevRe; pi[0] = l.prevIm;
    for (int k = 0; k < N; k++) { I[k] = ar[k] * cr[k] - ai[k] * ci[k]; Q[k] = ar[k] * ci[k] + ai[k] * cr[k]; }
    if constexpr (K == Oqpsk) {
        // Gardner on each rail in the carrier's frame. I has its symbols at a (the middle at m), Q half a symbol later (its middle at a)
        const cf32 h = sc.polar(1.f, -0.5 * l.cFreq);
        float re[N], im[N], hi[N];
        for (int k = 0; k < N; k++) {
            re[k] = mr[k] * cr[k] - mi[k] * ci[k];
            im[k] = mr[k + 1] * ci[k] + mi[k + 1] * cr[k];
            hi[k] = (mr[k + 1] * cr[k] - mi[k + 1] * ci[k]) * h.imag() + im[k] * h.real();
        }
        for (int k = 0; k < N; k++) { pr[k + 1] = I[k]; pi[k + 1] = im[k]; }
        for (int k = 0; k < N; k++) et[k] = within((pr[k] - pr[k + 1]) * re[k] + (pi[k] - pi[k + 1]) * Q[k], kMostTiming);
        for (int k = 0; k < N; k++) Q[k] = hi[k];
    } else {
        for (int k = 0; k < N; k++) { pr[k + 1] = ar[k]; pi[k + 1] = ai[k]; }
        for (int k = 0; k < N; k++) et[k] = within((pr[k] - pr[k + 1]) * mr[k] + (pi[k] - pi[k + 1]) * mi[k], kMostTiming);
    }
    l.prevRe = pr[N]; l.prevIm = pi[N];
    // BPSK: the quadrature part against the sign of I; QPSK: decision directed with the points on the diagonals
    if constexpr (K == Bpsk) for (int k = 0; k < N; k++) {
        const float p = I[k] * I[k] + Q[k] * Q[k] + 1e-12f;
        ec[k] = within(I[k] >= 0 ? Q[k] : -Q[k], kMostCarrier);
        lock[k] = (I[k] * I[k] - Q[k] * Q[k]) / p;
        ab[k] = std::fabs(I[k]);
        var[k] = Q[k] * Q[k];
    } else for (int k = 0; k < N; k++) {
        const float p = I[k] * I[k] + Q[k] * Q[k] + 1e-12f, r2 = I[k] * I[k] - Q[k] * Q[k], i2 = 2 * I[k] * Q[k];
        const float ar1 = std::fabs(I[k]), ai1 = std::fabs(Q[k]), er = ar1 - l.meanAbs, ei = ai1 - l.meanAbs;
        ec[k] = within(0.70710678f * ((I[k] >= 0 ? Q[k] : -Q[k]) - (Q[k] >= 0 ? I[k] : -I[k])), kMostCarrier);
        lock[k] = -(r2 * r2 - i2 * i2) / (p * p);                // -Re(z^4) / |z|^4
        ab[k] = 0.5f * (ar1 + ai1);
        var[k] = er * er + ei * ei;
    }
    const double e = sum<N>(et), c = sum<N>(ec);
    l.agc += 0.001f * (sum<N>(pw) - N * l.agc);
    l.lockM += 0.002f * (sum<N>(lock) - N * l.lockM);
    l.meanAbs += 0.002f * (sum<N>(ab) - N * l.meanAbs);
    float& v = K == Bpsk ? l.meanIm2 : l.meanErr2;
    v += 0.002f * (sum<N>(var) - N * v);
    const double turns = (l.cPhase + N * l.cFreq + l.cAlpha * c) / (2 * kPi);
    l.cPhase = 2 * kPi * (turns - (double)ifloor(turns + 0.5));
    l.cFreq += l.cBeta * c;
    l.spsEst = std::max(l.sps * 0.995, std::min(l.sps * 1.005, l.spsEst + l.tBeta * e));
    l.pos += N * l.spsEst + l.tAlpha * e * l.sps;   // kMostTiming: always forward
}

// N symbols. Their strobes are taken with the clock and the carrier known at the start, the loops then get the sum of the errors: eight symbols
// are short against both loops, and nothing in a block waits for the symbol before it.
template<int N> DECT2_SIMD_BODY void symbols(Keying keying, Loops& l, const dsp::StrobeBank& bank, const cf32* y, float* I, float* Q) {
    float mr[N + 1], mi[N + 1], ar[N], ai[N];
    const double half = l.spsEst / 2, p0 = (l.pos - half) * dsp::StrobeBank::kPhases + 0.5, ps = half * dsp::StrobeBank::kPhases;
    for (int k = 0; k < N; k++) bank.at2(y, (int64_t)(p0 + 2 * k * ps), (int64_t)(p0 + (2 * k + 1) * ps), &mr[k], &mi[k], &ar[k], &ai[k]);
    mr[N] = mi[N] = 0;
    if (keying == Oqpsk) bank.at(y, (int64_t)(p0 + 2 * N * ps), mr[N], mi[N]);
    if (keying == Bpsk) loopSymbols<N, Bpsk>(l, mr, mi, ar, ai, I, Q);
    else if (keying == Qpsk) loopSymbols<N, Qpsk>(l, mr, mi, ar, ai, I, Q);
    else loopSymbols<N, Oqpsk>(l, mr, mi, ar, ai, I, Q);
}
DECT2_SIMD_BODY void eightSymbolsBody(Keying keying, Loops& l, const dsp::StrobeBank& bank, const cf32* y, float* I, float* Q) { symbols<8>(keying, l, bank, y, I, Q); }
DECT2_AVX2_DISPATCH(void, eightSymbols, (Keying keying, Loops& l, const dsp::StrobeBank& bank, const cf32* y, float* I, float* Q), (keying, l, bank, y, I, Q))

void loopGains(double bnT, double zeta, double& alpha, double& beta) {
    const double th = bnT / (zeta + 1 / (4 * zeta)), d = 1 + 2 * zeta * th + th * th;
    alpha = 4 * zeta * th / d;
    beta = 4 * th * th / d;
}
} // namespace

struct GoesReceiver::Impl : Loops {
    std::mutex mu;
    GoesTelemetry pub;
    std::function<void(const std::string&)> logCb;
    std::function<void(const std::vector<uint8_t>&, int, int)> fileCb;
    std::function<void(const uint8_t*)> caduCb;     // every good frame as a 1024 byte CADU (mu)
    std::deque<std::vector<uint8_t>> caduIn;        // CADU files waiting to be decoded by the feed thread (mu)
    bool rsDual = true;                             // the Reed-Solomon symbol basis that last decoded (CCSDS dual basis, or conventional)
    uint64_t rsSwitches = 0;
    std::atomic<bool> resetReq{false}, clearReq{false};
    bool loadReq = false;                // loaded products (mu): the feed thread hands them to the assembler
    std::vector<std::shared_ptr<goes::Product>> loadIn;
    std::atomic<double> offset{0};
    double rateSet = 0;
    double symbolRate = kGoesSymbolRate;

    // front end
    double rate = 0, fs2 = 0;
    int D = 1, decPhase = 0;
    std::vector<float> lpf;               // D > 1: the filter before the decimation
    std::vector<float> decRe, decIm;      // its input: the last lpf.size() - 1 samples, then the new ones
    std::vector<cf32> mixed;
    dsp::StrobeBank bank;                 // the matched filter
    dsp::BlockMixer mixer;
    double appliedOffset = 0;
    double cfo = 0;                       // coarse carrier offset (Hz) the mixer takes out
    std::vector<cf32> y;                  // mixed and decimated, waiting for the clock
    bool acq = true, carrierLock = false;
    int64_t sinceAcq = 0, lowLock = 0;
    static constexpr int64_t kWideSyms = 20000;   // so many symbols after a start the carrier loop is wide, to lock
    uint64_t okAtAcq = 0;
    // Rest on noise (acq): the raw samples are only kept, and every kLookEvery of signal the last ones are looked at (goes_look.h). With a
    // carrier line in them the loops start on the samples kept, so the start of a signal is not lost.
    static constexpr double kLookEvery = 0.05;
    goes::CarrierLook looker;
    std::vector<cf32> keep;
    size_t lookLen = 0, keepLen = 0, keepNeed = 0;
    // Awake without a lock, the samples are kept again beside the loops and looked at: only without a line in them the loops stop
    enum Check { None, Lost, NoLock };
    Check check = None;
    int lostHere = 0;
    std::vector<double> tried;            // offsets that did not lock (a spur, a symbol rate line): another line goes first
    int64_t restIn = 0;                   // input samples passed at rest
    std::atomic<uint64_t> worked{0};      // input samples that went through the loops
    // symbols -> code
    int64_t symIdx = 0;
    std::vector<float> syncBuf;           // soft symbols (> 0 = code bit 1) for the sync search
    int64_t syncBase = 0;                 // symbol index of syncBuf[0]
    int64_t nextSearch = 0;
    bool firstSync = true;                // no frame start found yet since the loops started
    bool symSync = false, g2inv = true;
    bool havePair = false;                // the first of a pair waits for the second
    float firstOfPair = 0;
    static constexpr size_t kVitPairs = 32;   // the decoder's steps between two words are a multiple of this: no bit comes later for it
    dsp::BlockViterbi27 vit;
    std::array<int8_t, 2 * kVitPairs> soft{};
    size_t softPairs = 0;
    std::vector<uint64_t> decided;
    satweak::CaduRetry retry{1};         // second chance for failed frames: passes earned a frame
    int64_t vitBits = 0;                 // decoder output bits since its reset
    bool oqpsk = false;                   // Elektro HRIT 1.15 Msym/s: the Q rail starts half a symbol later (SatDump pipeline elektro_hrit); Q is taken half a symbol after I, after the carrier loop (timing())
    bool qpsk = false;                    // GK-2A HRIT: QPSK, G1 on I and G2 on Q; the receiver turns the serial order and polarity up in the sync search
    bool swapIQ = false;
    float lastQ = 0;                      // the Q of the last symbol
    std::string tag = "GOES HRIT";
    int dialect = 0;
    uint64_t asmPattern = 0, asmPatternNrz = 0;   // the sync word through the convolutional encoder, as sent plainly / NRZ-M coded
    bool nrzm = false;                    // the frame bits are differentially coded (GOES-19 HRIT): the decoded bit is the change of the code bit
    uint8_t nrzPrev = 0;
    // bits -> frames
    int fstate = 0;                       // 0 search, 1 collect, 2 check the sync word
    uint32_t reg = 0;
    int regBits = 0, collected = 0, misses = 0;
    bool invBits = false;
    uint8_t frame[meteor::kCodedBytes];
    int64_t lastGoodSym = 0;
    goes::Assembler asmb;
    // counters
    uint64_t frames = 0, ok = 0, bad = 0, corrected = 0;
    int64_t nIn = 0;
    double nextReport = 0;
    double levelAcc = 0;
    int64_t levelN = 0;
    static constexpr size_t kConstel = 512;
    std::array<cf32, kConstel> constel{};  // the last points
    size_t constelN = 0;                  // points since the start
    std::deque<float> snrH, errH, rateH;
    uint64_t lastOk = 0, lastCorr = 0, lastFrames = 0;
    std::deque<std::string> logLines;
    bool frameLockReported = false, carrierReported = false;
    uint64_t seq = 0;

    Impl() {
        asmPattern = meteor::encodedAsm();
        {
            meteor::ConvEncoder e;
            uint8_t x = 0;
            for (int i = 31; i >= 0; i--) { uint8_t a, b; x ^= (uint8_t)(meteor::kAsm >> i & 1); e.push(x, a, b); asmPatternNrz = asmPatternNrz << 2 | (uint64_t)a << 1 | b; }
        }
        asmb.onLog = [this](const std::string& s) { addLog(s, false); };
        asmb.onFile = [this](const std::vector<uint8_t>& f, int vc, int ap) {
            std::function<void(const std::vector<uint8_t>&, int, int)> cb;
            { std::lock_guard<std::mutex> lk(mu); cb = fileCb; }
            if (cb) cb(f, vc, ap);
        };
    }

    void addLog(const std::string& s, bool engine) {
        logLines.push_front(s);
        while (logLines.size() > kGoesLogMax) logLines.pop_back();
        if (engine) {
            std::function<void(const std::string&)> cb;
            { std::lock_guard<std::mutex> lk(mu); cb = logCb; }
            if (cb) cb(s);
        }
    }

    void setup(double r) {
        rate = r;
        D = std::max(1, (int)std::floor(r / (2.3 * symbolRate)));
        fs2 = r / D;
        sps = fs2 / symbolRate;
        if (D > 1) {
            // pass the whole root raised cosine band (0.75 of the symbol rate, flat), stop what would alias onto it after the decimation
            // (fs2 - 0.75 Rs): the middle of that gap is the cutoff, the gap sets the length
            const double passE = 0.8 * symbolRate, stopE = fs2 - 0.8 * symbolRate;
            const int n = 2 * (int)std::ceil(1.8 * r / std::max(1.0, stopE - passE)) * 1 + 1 + 4 * D;
            std::vector<float> h((size_t)n);
            const double fc = 0.5 * (passE + stopE) / r;
            double sum = 0;
            for (int i = 0; i < n; i++) {
                const double m = i - (n - 1) / 2.0, w = 0.42 - 0.5 * std::cos(2 * kPi * i / (n - 1)) + 0.08 * std::cos(4 * kPi * i / (n - 1));   // Blackman
                h[(size_t)i] = (float)(w * (std::fabs(m) < 1e-9 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m)));
                sum += h[(size_t)i];
            }
            for (auto& v : h) v = (float)(v / sum);
            lpf = std::move(h);
        }
        // four symbols to each side; an even number of samples
        bank.design(((int)std::ceil(4 * sps) + 1) & ~1, [&](double t) { return rrc(t / sps, kRolloff); });
        // a capture much wider than the signal: it may be anywhere in it
        looker.configure(r, symbolRate, qpsk ? 4 : 2, D, r > 3.0 * symbolRate);
        lookLen = looker.lookLen();
        keepLen = std::max(lookLen + looker.blockLen(), (size_t)(kLookEvery * r));
        loopGains(0.004, 0.707, tAlpha, tBeta);
        resetState();
    }

    void setRot() {
        mixer.set(-2 * kPi * (appliedOffset + cfo) / rate);
    }

    void resetCarrier() { cPhase = 0; cFreq = 0; lockM = 0; double a, b; loopGains(0.01, 0.707, a, b); cAlpha = a; cBeta = b; }

    void resetVit() { vit.reset(); retry.reset(); vitBits = 0; softPairs = 0; havePair = false; }

    void resetFec() {
        symSync = false; resetVit();
        fstate = 0; reg = 0; regBits = 0; collected = 0; misses = 0;
        syncBuf.clear(); syncBase = symIdx; nextSearch = symIdx + 2 * (int64_t)kFrameSyms + 64; firstSync = true;
    }

    // no signal: only keep the samples and look now and then
    void rest() {
        acq = true; carrierLock = false; keep.clear(); keepNeed = lookLen; tried.clear();
        cfo = 0; startLoops();
        constelN = 0;
        resetFec();
    }

    void startLoops() {
        setRot(); mixer.ph = 0;
        decPhase = 0; decRe.assign(D > 1 ? lpf.size() - 1 : 0, 0.f); decIm = decRe;
        y.clear(); pos = bank.half + 2 + sps; spsEst = sps; prevRe = prevIm = 0; agc = 1;
        resetCarrier();
        sinceAcq = 0; lowLock = 0; okAtAcq = ok; check = None; lostHere = 0;
        meanAbs = 0.5f; meanIm2 = 0.1f; meanErr2 = 0.1f; swapIQ = false;
    }

    void resetState() {
        appliedOffset = offset.load();
        rest();
        asmb.reset();
        frameLockReported = carrierReported = false;
    }

    // Is there a signal in the samples kept? An offset already tried only when there is no other
    goes::CarrierLook::Found findLine(goes::CarrierLook::Line& l) {
        size_t end = keep.size();
        while (end > 0 && keep[end - 1] == cf32(0, 0)) end--;      // the silence after the end of a recording hides nothing
        const size_t blocks = end / looker.blockLen();
        if (end < lookLen) return goes::CarrierLook::Nothing;
        return looker.find(keep.data() + (end - blocks * looker.blockLen()), blocks, appliedOffset, [&](double hz, double width) {
            return std::any_of(tried.begin(), tried.end(), [&](double r) { return std::fabs(hz - r) < width; });
        }, l);
    }

    void look() {
        goes::CarrierLook::Line l;
        if (findLine(l)) { restIn -= (int64_t)keep.size(); start(l); return; }
        // the end stays: a signal may have begun in it, too short to show
        keep.erase(keep.begin(), keep.end() - (std::ptrdiff_t)lookLen);
        keepNeed = keepLen;
    }

    // The input ends: what was kept since the last look
    void flush() {
        goes::CarrierLook::Line l;
        if (acq && findLine(l)) { restIn -= (int64_t)keep.size(); start(l); }
        if (!acq) drain();
        report();
    }

    // Awake, but no lock: is the line still there?
    void lookAgain() {
        const Check why = check;
        check = None;
        if (decoding()) { keep.clear(); return; }
        if (why == NoLock) { if (tried.size() > 6) tried.clear(); tried.push_back(cfo); }
        goes::CarrierLook::Line l;
        if (!findLine(l)) {
            std::vector<cf32> end(keep.end() - (std::ptrdiff_t)lookLen, keep.end());
            rest();
            keep.swap(end); keepNeed = keepLen;
            return;
        }
        // a fade: the loops are still on the line
        if (why == Lost && std::fabs(l.hz - carrierHz()) < 8 * looker.lineBinHz() && ++lostHere < 2) { keep.clear(); return; }
        resetFec();
        // after a few offsets that did not lock, only the end of the samples goes through the loops again
        if (tried.size() > 2) keep.erase(keep.begin(), keep.end() - (std::ptrdiff_t)lookLen);
        start(l);
    }

    // the loops start where the signal in the samples kept begins
    void start(const goes::CarrierLook::Line& l) {
        cfo = l.hz;
        startLoops();
        acq = false;
        front(keep.data(), keep.size(), true);
        y.erase(y.begin(), y.begin() + (std::ptrdiff_t)signalStart(lookLen / (size_t)D));
        keep.clear();
        timing();
    }

    // Where in y the signal just found begins: the loops wander on the noise before it and then take longer. The carrier line is followed back
    // in short pieces; the start is where the sum of what they have above a quarter of the line is largest. Not clear: everything.
    size_t signalStart(size_t inLook) const {
        std::vector<cf32> f(y.size());
        for (size_t i = (size_t)bank.half; i + (size_t)bank.half < y.size(); i++) { float re, im; bank.at(y.data(), (int64_t)i * dsp::StrobeBank::kPhases, re, im); f[i] = cf32(re, im); }
        const size_t piece = qpsk ? 2048 : 512, pieces = y.size() / piece, tail = std::min(pieces, inLook / piece);
        if (tail == 0) return 0;
        std::vector<double> m(pieces);
        for (size_t p = 0; p < pieces; p++) {
            cf32 sum(0, 0);
            for (size_t i = p * piece; i < (p + 1) * piece; i++) {
                cf32 v = f[i] / std::sqrt(std::norm(f[i]) + 1e-30f);
                v *= v;
                sum += qpsk ? v * v : v;
            }
            m[p] = (double)std::norm(sum) / (double)piece;
        }
        double line = 0;
        for (size_t p = pieces - tail; p < pieces; p++) line += m[p] / (double)tail;
        if (line < 6) return 0;
        double acc = 0, top = 0;
        size_t from = pieces;
        for (size_t p = pieces; p-- > 0;) { acc += std::min(m[p], line) - (2 + (line - 2) / 4); if (acc > top) { top = acc; from = p; } }
        return from == pieces || from < 2 ? 0 : (from - 1) * piece;   // a piece early
    }

    // ---- N symbols out of the loops
    template<int N> void block() {
        float I[N], Q[N];
        const Keying keying = !qpsk ? Bpsk : oqpsk ? Oqpsk : Qpsk;
        if constexpr (N == 8) eightSymbols(keying, *this, bank, y.data(), I, Q);
        else symbols<N>(keying, *this, bank, y.data(), I, Q);
        for (int k = 0; k < N; k++) constel[(constelN + (size_t)k) % kConstel] = cf32(I[k], Q[k]);
        constelN += N;
        if (!acq) {
            const int64_t was = sinceAcq;
            sinceAcq += N;
            if (was < kWideSyms && sinceAcq >= kWideSyms) { double a, b; loopGains(qpsk ? 0.004 : 0.008, 0.707, a, b); cAlpha = a; cBeta = b; }
            if (sinceAcq > 30000) {
                const float onT = qpsk ? 0.2f : 0.35f, offT = qpsk ? 0.1f : 0.2f;
                const bool l = lockM > onT;
                if (l != carrierLock) {
                    carrierLock = l;
                    if (l && !carrierReported) { carrierReported = true; char b[96]; snprintf(b, sizeof b, "%s: carrier locked, offset %.1f kHz", tag.c_str(), carrierHz() / 1000); addLog(b, true); }
                }
                lowLock = lockM < offT ? lowLock + N : 0;
                if (lowLock > 60000 && check == None) { lowLock = 0; check = Lost; }
                // never locked to this one: try another line
                if (!carrierLock && ok == okAtAcq && sinceAcq > 120000 && check == None) { sinceAcq = 30001; check = NoLock; }
            }
        }
        // soft code bits: BPSK +1 is code bit 0; QPSK sends G1 on I and G2 on Q
        constexpr int kMostCode = 2 * N;
        const int n = qpsk ? 2 * N : N;
        float s[kMostCode], swapped[kMostCode];
        if (!qpsk) for (int k = 0; k < N; k++) s[k] = -I[k];
        else for (int k = 0; k < N; k++) { s[2 * k] = -I[k]; s[2 * k + 1] = -Q[k]; }
        syncBuf.insert(syncBuf.end(), s, s + n);
        symIdx += n;
        if (symSync) {
            if (swapIQ) { swapRails(s, n, lastQ, swapped); code(swapped, (size_t)n); }
            else code(s, (size_t)n);
        }
        lastQ = Q[N - 1];
        if (symIdx >= nextSearch) syncSearch();
    }

    // The pairs (I, Q) as they are when the carrier loop is locked a quarter turn off. Offset QPSK has its rails a symbol apart then: the first of
    // the pair is the Q of the symbol before
    void swapRails(const float* s, int n, float q, float* out) const {
        for (int k = 0; k + 1 < n; k += 2) { out[k] = !oqpsk ? s[k + 1] : k ? s[k - 1] : -q; out[k + 1] = s[k]; }
    }

    // soft code symbols, in the order of the encoder, from the start of a pair on
    void code(const float* s, size_t n) {
        const float sc = 40.f / std::max(0.05f, meanAbs);
        size_t i = 0;
        if (havePair && n > 0) { pair(firstOfPair, s[i++], sc); havePair = false; }
        for (; i + 1 < n; i += 2) pair(s[i], s[i + 1], sc);
        if (i < n) { firstOfPair = s[i]; havePair = true; }
    }
    // the block decoder takes five bits, the second try seven
    inline __attribute__((always_inline)) void pair(float a, float b, float sc) {
        constexpr float kFive = 14.f / 40.f, kTop = (float)dsp::BlockViterbi27::kMax;
        a *= sc; b *= g2inv ? -sc : sc;
        retry.push((int)within(a, 127.f), (int)within(b, 127.f));
        soft[2 * softPairs] = (int8_t)((int)(within(a * kFive, kTop) + 64.5f) - 64);
        soft[2 * softPairs + 1] = (int8_t)((int)(within(b * kFive, kTop) + 64.5f) - 64);
        if (++softPairs < kVitPairs) return;
        softPairs = 0;
        decided.clear();
        vit.push(soft.data(), kVitPairs, decided);
        for (uint64_t w : decided) frameBits(w);
    }

    // the symbols' time passed, also at rest
    int64_t passedSyms() const { return symIdx + (int64_t)((double)restIn / rate * symbolRate * (qpsk ? 2 : 1)); }
    bool decoding() const { return ok && passedSyms() - lastGoodSym < 4 * kFrameSyms; }
    double minInputRate() const { return std::max(200000.0, 2.1 * symbolRate); }
    double carrierHz() const { return cfo + cFreq / (2 * kPi) * symbolRate; }

    // ---- where the frames start in the code symbols, the pairing and the G2 polarity
    void syncSearch() {
        const int64_t need = (int64_t)kSyncFrames * kFrameSyms + 64;
        if ((int64_t)syncBuf.size() > need) {
            syncBuf.erase(syncBuf.begin(), syncBuf.end() - need);
            syncBase = symIdx - need;
        }
        // right after a start two sync words do, when they fit well: a signal that has just begun is decoded from its first frames on
        const int words = (int)std::min<int64_t>(kSyncFrames, ((int64_t)syncBuf.size() - 64) / kFrameSyms);
        nextSearch = symIdx + (int64_t)kFrameSyms * (words < kSyncFrames ? 1 : fstate == 0 ? 2 : 4);
        if (fstate != 0 || words < 2 || acq) return;
        std::vector<float> syncBuf2;
        if (qpsk) { syncBuf2.resize(syncBuf.size()); swapRails(syncBuf.data(), (int)syncBuf.size(), 0, syncBuf2.data()); }
        // the 52 code bits of the sync word that do not depend on the encoder state, as +-1, plain and NRZ-M coded (a differentially
        // coded stream only differs by a sign, which the search ignores)
        float pat[2][64];
        for (int j = 0; j < 64; j++) for (int d = 0; d < 2; d++) pat[d][j] = (((d ? asmPatternNrz : asmPattern) >> (63 - j)) & 1) ? 1.f : -1.f;
        double norm = 0;
        for (float v : syncBuf) norm += std::fabs(v);
        norm /= (double)syncBuf.size();
        double best = 0;
        int bo = 0, bg = 0, bb = 0;
        // QPSK: the stream in the order I, Q and with I and Q swapped (a quarter turn of the carrier loop's lock point swaps them), only
        // at whole symbols (even offsets)
        for (int buf = 0; buf < (qpsk ? 2 : 1); buf++) {
            const std::vector<float>& sb = buf ? syncBuf2 : syncBuf;
            for (int o = 0; o < kFrameSyms; o += qpsk ? 2 : 1)
                for (int g = 0; g < 4; g += 2) {
                    float sc[2] = {};
                    for (int m = 0; m < words; m++) {
                        const float* sp = sb.data() + o + (size_t)m * kFrameSyms;
                        float c[4] = {};
                        for (int j = 12; j < 64; j += 4) for (int i = 0; i < 4; i++) c[i] += sp[j + i] * pat[g / 2][j + i];
                        const float even = c[0] + c[2], odd = c[1] + c[3];     // the other G2 polarity turns the odd bits over
                        sc[0] += std::fabs(even + odd); sc[1] += std::fabs(even - odd);
                    }
                    for (int i = 0; i < 2; i++) if (sc[i] > best) { best = sc[i]; bo = o; bg = g + i; bb = buf; }
                }
        }
        const double q = best / (words * 52.0 * std::max(1e-9, norm));
        if (q < (words < kSyncFrames ? 0.65 : 0.45)) return;
        const std::vector<float>& sb = bb ? syncBuf2 : syncBuf;
        const int64_t start = syncBase + bo;
        symSync = true;
        swapIQ = bb == 1;
        g2inv = (bg & 1) == 1;
        if (nrzm != (bg >= 2)) { nrzm = bg >= 2; addLog(nrzm ? (tag + ": differential (NRZ-M) coded frames") : (tag + ": frames coded without NRZ-M"), true); }
        nrzPrev = 0;
        resetVit();
        fstate = 0; reg = 0; regBits = 0;
        // run the Viterbi decoder over what is buffered from a little before the newest sync word on (after a start: the first one), so
        // this frame is not lost
        const int64_t from = std::max(syncBase, start + (int64_t)(firstSync ? 0 : words - 1) * kFrameSyms - 256);
        const int64_t k = from + ((from - start) & 1);
        code(sb.data() + (k - syncBase), (size_t)(symIdx - k));
        firstSync = false;
    }

    // ---- decoded bits: the sync word and the 1020 bytes behind it
    void frameBits(uint64_t w) {   // the oldest at the top
        if (nrzm) { const uint64_t d = w ^ (w >> 1 | (uint64_t)nrzPrev << 63); nrzPrev = (uint8_t)(w & 1); w = d; }
        for (int n = 64; n > 0;) {
            if (fstate != 1) { frameBit((uint8_t)(w >> 63)); w <<= 1; n--; continue; }
            // inside a frame: up to the end of its next byte
            const int at = collected & 7, m = std::min(8 - at, n);
            const uint64_t v = invBits ? ~w : w;
            frame[collected >> 3] |= (uint8_t)((uint8_t)(v >> 56 & (0xFF00 >> m & 0xFF)) >> at);
            w <<= m; n -= m; collected += m; vitBits += m;
            if (collected == meteor::kCodedBytes * 8) { doFrame(); fstate = 2; reg = 0; regBits = 0; }
        }
    }
    void frameBit(uint8_t bit) {   // the search for the sync word, and the check of the next one
        vitBits++;
        if (fstate == 0) {
            reg = reg << 1 | bit;
            if (++regBits < 32) return;
            const int e = ::dect2::bits::popcount((uint32_t)(reg ^ meteor::kAsm)), ei = ::dect2::bits::popcount((uint32_t)(reg ^ ~meteor::kAsm));
            if (e <= 3 || ei <= 3) { invBits = ei < e; fstate = 1; collected = 0; misses = 0; memset(frame, 0, sizeof frame); }
            return;
        }
        reg = reg << 1 | bit;
        if (++regBits < 32) return;
        const int e = ::dect2::bits::popcount((uint32_t)(reg ^ (invBits ? ~meteor::kAsm : meteor::kAsm)));
        const int ei = ::dect2::bits::popcount((uint32_t)(reg ^ (invBits ? meteor::kAsm : ~meteor::kAsm)));
        if (ei <= 3) { invBits = !invBits; misses = 0; }       // a 180 degree slip of the carrier loop
        else if (e <= 6) misses = 0;
        else if (++misses > 3) { fstate = 0; regBits = 0; reg = 0; return; }
        fstate = 1; collected = 0; memset(frame, 0, sizeof frame);
    }

    void doFrame() {
        frames++;
        uint8_t v[meteor::kVcduBytes];
        // the code is the CCSDS (255,223) one; whether the symbols are sent in the dual basis or the conventional one is tried both ways
        // (a wrong basis never decodes), and the one that works is used first from then on
        int r = meteor::decodeCadu(frame, v, rsDual);
        if (r < 0) {
            const int r2 = meteor::decodeCadu(frame, v, !rsDual);
            if (r2 < 0) {
                r = retry.decode(frame, v, rsDual, vitBits, invBits, nrzm);
                if (r < 0) { bad++; return; }
            } else {
            rsDual = !rsDual; rsSwitches++;
            char b[96]; snprintf(b, sizeof b, "%s: Reed-Solomon symbols are in the %s basis", tag.c_str(), rsDual ? "dual (CCSDS)" : "conventional");
            addLog(b, true);
            r = r2;
            }
        }
        {
            std::function<void(const uint8_t*)> cb;
            { std::lock_guard<std::mutex> lk(mu); cb = caduCb; }
            if (cb) { uint8_t cadu[meteor::kCaduBytes]; cadu[0] = 0x1A; cadu[1] = 0xCF; cadu[2] = 0xFC; cadu[3] = 0x1D; memcpy(cadu + 4, frame, sizeof frame); meteor::pnXor(cadu + 4, sizeof frame); cb(cadu); }
        }
        ok++;
        tried.clear();
        corrected += (uint64_t)r;
        lastGoodSym = passedSyms();
        if (!frameLockReported) { frameLockReported = true; addLog(tag + ": frames found, decoding", true); }
        asmb.push(v, (double)nIn / std::max(1.0, rate));
    }

    // ---- a .cadu file (1024 byte frames: sync word, then the 1020 bytes derandomised or as sent) through Reed-Solomon and the upper layers
    void drainCadu() {
        for (;;) {
            std::vector<uint8_t> d;
            {
                std::lock_guard<std::mutex> lk(mu);
                if (caduIn.empty()) return;
                d = std::move(caduIn.front());
                caduIn.pop_front();
            }
            uint64_t good = 0, badN = 0;
            // one frame through Reed-Solomon (decodeCadu() takes the randomised bytes; rnd: the file holds them derandomised, so randomise again)
            auto tryFrame = [&](size_t o, int rnd, uint8_t* v, bool strict) {
                uint8_t cw[meteor::kCodedBytes];
                memcpy(cw, d.data() + o + 4, sizeof cw);
                if (rnd) meteor::pnXor(cw, sizeof cw);
                for (int b = 0; b < 2; b++) {
                    const int r = meteor::decodeCadu(cw, v, b == 0 ? rsDual : !rsDual);
                    // the randomising sequence is itself a code word, so the wrong choice can pass Reed-Solomon, but not the VCDU header
                    meteor::Vcdu hv;
                    if (r >= 0 && (!strict || meteor::parseVcdu(v, hv))) { if (b == 1) rsDual = !rsDual; return r; }
                }
                return -1;
            };
            // as sent (randomised) or derandomised like SatDump's files: the one that decodes more of the first frames is used for the file
            int score[2] = {0, 0};
            for (size_t o = 0, k = 0; o + meteor::kCaduBytes <= d.size() && k < 24; o += meteor::kCaduBytes, k++)
                for (int rnd = 0; rnd < 2; rnd++) { uint8_t v[meteor::kVcduBytes]; score[rnd] += tryFrame(o, rnd, v, true) >= 0; }
            const int rnd = score[1] > score[0] ? 1 : 0;
            for (size_t o = 0; o + meteor::kCaduBytes <= d.size(); o += meteor::kCaduBytes) {
                uint8_t v[meteor::kVcduBytes];
                const int r = tryFrame(o, rnd, v, false);
                frames++;
                if (r < 0) { bad++; badN++; continue; }
                ok++; good++; corrected += (uint64_t)r;
                asmb.push(v, 0.0);
            }
            char b[96]; snprintf(b, sizeof b, "%s: CADU file, %llu frames decoded, %llu failed", tag.c_str(), (unsigned long long)good, (unsigned long long)badN);
            addLog(b, true);
        }
    }

    // ---- input
    void timing() {
        while (pos + 8 * spsEst + bank.half + 1 < (double)y.size()) {
            // the wide loop goes symbol by symbol: with its errors up to eight symbols late, offset QPSK near its threshold locks later
            if (sinceAcq < kWideSyms) for (int k = 0; k < 8; k++) block<1>();
            else block<8>();
        }
        tidy();
    }
    // the input ends: the symbols that wait for a block of eight. More samples may follow
    void drain() {
        while (pos + spsEst + bank.half + 1 < (double)y.size()) block<1>();
        tidy();
    }
    void tidy() {
        const double done = std::floor(pos - spsEst - bank.half - 1);
        if (done > 0) { y.erase(y.begin(), y.begin() + (std::ptrdiff_t)done); pos -= done; }
    }

    // a few thousand samples at a time: they stay in the processor's first cache
    void work(const cf32* x, size_t n, bool clean) {
        for (size_t i = 0; i < n; i += kWork) { front(x + i, std::min(kWork, n - i), clean); timing(); }
    }

    void feed(const cf32* x, size_t n, bool level = true) {
        const double off = offset.load();
        if (off != appliedOffset) { appliedOffset = off; setRot(); }
        bool clean = level;                                  // the level shows that no sample is damaged
        for (size_t i = 0; level && i < n; i += 256) {
            const float* f = reinterpret_cast<const float*>(x + i);
            const size_t m = 2 * std::min<size_t>(256, n - i);
            float a[8] = {}, rest = 0;
            size_t k = 0;
            for (; k + 8 <= m; k += 8) for (int j = 0; j < 8; j++) a[j] += f[k + j] * f[k + j];
            for (; k < m; k++) rest += f[k] * f[k];
            for (float v : a) rest += v;
            if (!(rest < kSane)) { clean = false; rest = 0; for (k = 0; k < m / 2; k++) rest += std::norm(finite(x[i + k])); }
            levelAcc += rest;
        }
        if (level) levelN += (int64_t)n;
        while (acq && n > 0) {
            const size_t k = std::min(n, keepNeed - keep.size());
            keepSamples(x, k, clean);
            x += k; n -= k; nIn += (int64_t)k; restIn += (int64_t)k;
            if (keep.size() == keepNeed) look();
        }
        // in pieces, so that a signal that ends in a long input goes back to rest soon
        while (n > 0) {
            const size_t k = std::min(kPiece, n);
            work(x, k, clean);
            if (check != None) {
                keepSamples(x, k, clean);
                if (keep.size() >= keepLen) lookAgain();
            }
            x += k; n -= k; nIn += (int64_t)k;
            if (acq) { feed(x, n, false); return; }
        }
    }
    static constexpr size_t kPiece = 1 << 16, kWork = 4096;
    static constexpr float kSane = 1e30f;
    static cf32 finite(cf32 v) { return std::norm(v) < kSane ? v : cf32(0, 0); }   // a damaged sample counts as nothing

    void keepSamples(const cf32* x, size_t n, bool clean) {
        const size_t from = keep.size();
        keep.insert(keep.end(), x, x + n);
        if (clean) return;
        for (size_t i = from; i < keep.size(); i += 256) {
            const size_t e = std::min(keep.size(), i + 256);
            const float* f = reinterpret_cast<const float*>(keep.data());
            float a[8] = {};
            size_t k = 2 * i;
            for (; k + 8 <= 2 * e; k += 8) for (size_t j = 0; j < 8; j++) a[j] += f[k + j] * f[k + j];
            for (; k < 2 * e; k++) a[0] += f[k] * f[k];
            if (!(a[0] + a[1] + a[2] + a[3] + a[4] + a[5] + a[6] + a[7] < kSane)) for (k = i; k < e; k++) keep[k] = finite(keep[k]);
        }
    }

    // clean: no sample is damaged
    void front(const cf32* x, size_t n, bool clean) {
        worked.fetch_add(n, std::memory_order_relaxed);
        std::vector<cf32> ok;
        if (!clean) { ok.resize(n); std::transform(x, x + n, ok.begin(), finite); x = ok.data(); }
        const size_t at = y.size();
        if (D == 1) { y.resize(at + n); mixer.mix(x, n, y.data() + at); return; }
        mixed.resize(n);
        mixer.mix(x, n, mixed.data());
        const size_t past = lpf.size() - 1, first = (size_t)(D - 1 - decPhase), m = ((size_t)decPhase + n) / (size_t)D;
        decRe.resize(past + n); decIm.resize(past + n);
        for (size_t i = 0; i < n; i++) { decRe[past + i] = mixed[i].real(); decIm[past + i] = mixed[i].imag(); }
        if (m > 0) {
            std::vector<float> re(m), im(m);
            dect2::desamp(decRe.data() + first, D, lpf.data(), re.data(), (int)m, (int)lpf.size());
            dect2::desamp(decIm.data() + first, D, lpf.data(), im.data(), (int)m, (int)lpf.size());
            y.resize(at + m);
            for (size_t i = 0; i < m; i++) y[at + i] = cf32(re[i], im[i]);
        }
        decPhase = (int)(((size_t)decPhase + n) % (size_t)D);
        decRe.erase(decRe.begin(), decRe.begin() + (std::ptrdiff_t)n); decIm.erase(decIm.begin(), decIm.begin() + (std::ptrdiff_t)n);
    }

    void report() {
        GoesTelemetry t;
        const bool decoding = this->decoding();
        t.state = decoding ? 3 : fstate != 0 ? 2 : carrierLock ? 1 : 0;
        t.cfoHz = carrierHz();
        const float n2 = std::max(1e-9f, 2 * meanIm2);
        // Es/N0 of a symbol: BPSK A^2 / (2 sigma^2); QPSK 2 a^2 / E|error|^2 (a: the amplitude of each component)
        t.snrDb = qpsk ? (float)(10 * std::log10(std::max(1e-6f, 2 * meanAbs * meanAbs / std::max(1e-9f, meanErr2))))
                       : (float)(10 * std::log10(std::max(1e-6f, meanAbs * meanAbs / n2)));
        if (acq) t.snrDb = 0;
        t.qpsk = qpsk;
        t.levelDb = levelN ? (float)(10 * std::log10(std::max(1e-20, levelAcc / levelN))) : -200.f;
        levelAcc = 0; levelN = 0;
        t.dataValid = t.state >= 3;
        t.blocksOk = ok; t.blocksBad = bad;
        t.timeSec = nIn / std::max(1.0, rate);
        t.inputRate = rate;
        t.symbolRate = fs2 / std::max(1e-9, spsEst);
        t.carrierLock = carrierLock || decoding;
        t.frameLock = fstate != 0;
        t.invertedG2 = g2inv;
        t.rsDualBasis = rsDual;
        t.lockMetric = std::max(0.f, lockM);
        const uint64_t df = frames - lastFrames, dc = corrected - lastCorr, dok = ok - lastOk;
        t.rsByteErrors = df ? (float)dc / (float)(df * meteor::kCodedBytes) : 0.f;
        t.frames = frames; t.rsCorrected = corrected;
        t.vcdus = asmb.vcdus; t.fillVcdus = asmb.fillVcdus; t.vcduGaps = asmb.vcduGaps; t.packets = asmb.packets; t.crcErrors = asmb.crcErrors;
        t.files = asmb.files; t.fileErrors = asmb.fileErrors; t.scid = asmb.scid;
        for (int v = 0; v < 63; v++) if (asmb.perVcid[v]) t.vcids.emplace_back(v, asmb.perVcid[v]);
        t.constellation.clear();
        for (size_t i = constelN - std::min(constelN, kConstel); i < constelN; i++) t.constellation.push_back(constel[i % kConstel]);
        auto push = [](std::deque<float>& h, float v) { h.push_back(v); if (h.size() > kGoesHist) h.pop_front(); };
        push(snrH, t.snrDb); push(errH, t.rsByteErrors * 100.f); push(rateH, (float)dok * 4.f);
        lastFrames = frames; lastCorr = corrected; lastOk = ok;
        t.snrHist.assign(snrH.begin(), snrH.end());
        t.errHist.assign(errH.begin(), errH.end());
        t.rateHist.assign(rateH.begin(), rateH.end());
        t.products = asmb.products();
        t.log.assign(logLines.begin(), logLines.end());
        std::lock_guard<std::mutex> lk(mu);
        t.seq = ++seq;
        pub = std::move(t);
    }
};

GoesReceiver::GoesReceiver() : p_(std::make_unique<Impl>()) {}
GoesReceiver::~GoesReceiver() = default;

void GoesReceiver::configure(double r) {
    Impl& m = *p_;
    { std::lock_guard<std::mutex> lk(m.mu); m.rateSet = r; }
    if (r <= 0) return;
    m.setup(r);
    m.nIn = 0; m.nextReport = 0.25 * r;
}
void GoesReceiver::setSymbolRate(double hz) {
    if (!(hz > 1000)) hz = kGoesSymbolRate;
    p_->symbolRate = hz;
    const double r = p_->rateSet;
    if (r > 0) configure(r);
}
double GoesReceiver::symbolRate() const { return p_->symbolRate; }
uint64_t GoesReceiver::demodulated() const { return p_->worked.load(std::memory_order_relaxed); }
void GoesReceiver::setSignalOffset(double hz) { p_->offset = hz; }
void GoesReceiver::setQpsk(bool on) {
    if (p_->qpsk == on) return;
    p_->qpsk = on;
    const double r = p_->rateSet;
    if (r > 0) configure(r);
}
void GoesReceiver::setOqpsk(bool on) {
    if (p_->oqpsk == on && p_->qpsk == on) return;
    p_->oqpsk = on; p_->qpsk = on;
    const double r = p_->rateSet;
    if (r > 0) configure(r);
}
void GoesReceiver::setDialect(int d, const std::string& tag) {
    p_->dialect = d;
    p_->tag = tag;
    p_->asmb.setDialect(d);
}
void GoesReceiver::setKeys(const std::vector<std::pair<int, std::array<uint8_t, 8>>>& keys) { p_->asmb.setKeys(keys); }
bool GoesReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= p_->minInputRate() - 1; }
void GoesReceiver::reset() { p_->resetReq = true; }
void GoesReceiver::clearProducts() {
    { std::lock_guard<std::mutex> lk(p_->mu); p_->pub.products.clear(); p_->pub.log.clear(); p_->loadReq = false; p_->loadIn.clear(); p_->pub.seq++; }
    p_->clearReq = true;
}

namespace {
// a product as the results file holds it (Product itself carries a mutex)
struct GoesProductRec {
    uint64_t id = 0;
    int kind = 0, vcid = 0, apid = 0;
    goes::Headers hdr;
    std::string name;
    double startSec = 0;
    int w = 0, h = 0;
    std::vector<uint8_t> pix, rowDone;
    int rowsDone = 0, segsDone = 0, segsTotal = 0;
    std::vector<uint8_t> data;
    std::string text, innerName;
    bool complete = false, errors = false;
    uint64_t version = 0, bytes = 0;
};
constexpr size_t kGoesSaveBytes = 48u << 20;   // the newest products up to this many bytes of pictures and data go into the file
} // namespace

// the products already stay through reset() and configure(): only Clear empties them
void GoesReceiver::clearResults() { clearProducts(); }
std::string GoesReceiver::saveResults() const {
    std::vector<std::shared_ptr<goes::Product>> list;
    { std::lock_guard<std::mutex> lk(p_->mu); list = p_->loadReq ? p_->loadIn : p_->pub.products; }
    std::vector<GoesProductRec> v;
    size_t total = 0;
    for (const auto& q : list) {
        if (!q) continue;
        GoesProductRec r;
        r.id = q->id; r.kind = q->kind; r.vcid = q->vcid; r.apid = q->apid; r.hdr = q->hdr; r.name = q->name; r.startSec = q->startSec;
        {
            std::lock_guard<std::mutex> pl(q->mu);
            r.w = q->w; r.h = q->h; r.pix = q->pix; r.rowDone = q->rowDone; r.rowsDone = q->rowsDone; r.segsDone = q->segsDone; r.segsTotal = q->segsTotal;
            r.data = q->data; r.text = q->text; r.innerName = q->innerName; r.complete = q->complete; r.errors = q->errors; r.version = q->version; r.bytes = q->bytes;
        }
        total += r.pix.size() + r.data.size() + r.text.size();
        if (total > kGoesSaveBytes && !v.empty()) break;
        v.push_back(std::move(r));
    }
    return results::pack(v);
}
bool GoesReceiver::loadResults(const std::string& blob) {
    std::vector<GoesProductRec> v;
    if (!results::unpack(blob, v)) return false;
    std::vector<std::shared_ptr<goes::Product>> list;
    for (auto& r : v) {
        auto q = std::make_shared<goes::Product>();
        q->id = r.id; q->kind = r.kind; q->vcid = r.vcid; q->apid = r.apid; q->hdr = r.hdr; q->name = r.name; q->startSec = r.startSec;
        q->w = r.w; q->h = r.h; q->pix = std::move(r.pix); q->rowDone = std::move(r.rowDone); q->rowsDone = r.rowsDone; q->segsDone = r.segsDone; q->segsTotal = r.segsTotal;
        q->data = std::move(r.data); q->text = std::move(r.text); q->innerName = std::move(r.innerName); q->complete = r.complete; q->errors = r.errors; q->version = r.version; q->bytes = r.bytes;
        list.push_back(std::move(q));
    }
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->pub.products = list;
    p_->loadIn = std::move(list); p_->loadReq = true;
    p_->pub.seq++;
    return true;
}

void GoesReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false) && m.rate > 0) m.resetState();
    {
        std::lock_guard<std::mutex> lk(m.mu);
        if (m.loadReq) { m.asmb.adopt(std::move(m.loadIn)); m.loadIn.clear(); m.loadReq = false; }
    }
    if (m.clearReq.exchange(false)) {
        m.asmb.clear(); m.logLines.clear();
        m.frames = m.ok = m.bad = m.corrected = 0; m.lastFrames = m.lastCorr = m.lastOk = 0;
    }
    m.drainCadu();
    if (m.rate <= 0 || n == 0) return;
    // in pieces of at most a quarter second, so the reports keep their pace
    size_t i = 0;
    while (i < n) {
        const size_t left = (size_t)std::max<int64_t>(1, (int64_t)m.nextReport - m.nIn);
        const size_t k = std::min(n - i, left);
        if (m.rate >= m.minInputRate() - 1) m.feed(x + i, k);
        else m.nIn += (int64_t)k;
        i += k;
        if ((double)m.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); }
    }
}

void GoesReceiver::flush() {
    Impl& m = *p_;
    if (m.rate > 0 && m.rate >= m.minInputRate() - 1) m.flush();
}

bool GoesReceiver::telemetry(GoesTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
void GoesReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->logCb = std::move(cb); }
void GoesReceiver::setCaduCallback(std::function<void(const uint8_t*)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->caduCb = std::move(cb); }
void GoesReceiver::importCadu(std::vector<uint8_t> data) { std::lock_guard<std::mutex> lk(p_->mu); p_->caduIn.push_back(std::move(data)); }
void GoesReceiver::setFileCallback(std::function<void(const std::vector<uint8_t>&, int, int)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->fileCb = std::move(cb); }

ModeTuning goesTuning() {
    ModeTuning t;
    t.stdMode = 62; t.id = "goes"; t.name = "GOES HRIT";
    t.minMhz = 1670; t.maxMhz = 1710; t.defMhz = 1694.1;   // GOES-R series HRIT / EMWIN downlink
    t.sampleRate = 2400000;                               // RTL-SDR friendly; 2.6 samples a symbol
    t.basebandHz = 0;
    t.bandwidthMhz = 1.4;                                 // 927 ksym/s x (1 + 0.5) roll-off
    t.minSampleRate = 2000000;
    t.tuneOffsetHz = 0;
    return t;
}

} // namespace dect2
