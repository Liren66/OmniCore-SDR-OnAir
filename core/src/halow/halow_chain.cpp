// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow (802.11ah) receive chain at one internal rate (halow_chain.h): front end, STF detector, and per candidate the long training symbols, the
// SIG field of the S1G_1M / S1G_SHORT / S1G_LONG preambles and the data field. IEEE 802.11-2020 clause 23 (S1G PHY).
//
// The STF repeats every 8 us at every width, so a delay-and-correlate detector (lag 8 us) finds a preamble and estimates the carrier offset. For each candidate
// every width of the chain is tried: the long training symbols are matched for timing, the residual offset and the channel are estimated from them, the SIG
// field is decoded (BPSK, rate 1/2; the short and long preambles told apart by the rotation of the second SIG symbol) and must agree with the width and carry a
// valid MCS / stream combination; then the data field is decoded when it is one spatial stream of BCC.
#include "dect2/halow/halow_chain.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/halow/halow_demod.h"
#include "dect2/halow/halow_search.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <deque>
#include "dect2/common/mathconst.h"

namespace dect2 {

using namespace halow;

namespace {
using dect2::math::kPi;
constexpr float kThr = 0.30f;           // detector threshold on the normalised correlation

struct Hyp { int w; int64_t b1; double q; };   // width, first long training symbol, quality of the match

struct Cand {
    int64_t fire = 0;
    double cfo = 0;                      // from the STF
    int stage = 0;                       // 0 preamble not yet looked at, 1 training field matched, waiting for the SIG field, 2 SIG read, waiting for the data field
    std::vector<Hyp> hyps;               // the widths whose training field matched, the best first
    int64_t s0 = 0;                      // first sample of the working segment
    double cfoTotal = 0;
    int w = 0;
    int64_t b1 = 0;                      // first long training symbol
    Sig sig;
    std::vector<cf32> H;
    float sigma2 = 1e-9f;                // noise power of one tone of the training symbols' spectrum
    float rssi = -200, snr = 0;
    int64_t needEnd = 0;
};

struct Seg {
    std::vector<cf32> x;
    int64_t s0 = 0;
};
}

struct HalowChain::Impl {
    HalowChain& self;
    const double inRate, Ri;
    const int S, N, lag, kW, kRunMin, delta, back;
    int64_t trainLen = 0;                // from the detection to the end of the last training symbol looked at
    std::vector<int> widths;
    int mask = 31;
    Demod dm;
    Stats st;
    // front end: mixer, then nothing when the input already is at the chain rate, else the exact (windowed sinc) resampler: a linear interpolator would
    // make the channel vary with the sample phase, which BPSK survives and 64-QAM does not
    bool direct = true, mix = false;
    Turner lo;
    ExactResampler rs;
    std::vector<cf32> mixed;
    // the stretches to look at, and the input consumed: between them the chain stands still, and its buffer starts anew with the next one
    std::deque<HalowSearch::Span> todo;
    bool on = false;
    int64_t fed = -1;                    // the next input sample
    // the samples at the chain rate, numbered base .. g - 1 on the clock of the input
    std::vector<cf32> buf;
    int64_t base = 0, g = 0;
    // detector: next sample, sliding sums
    std::vector<float> pRe, pIm, q1, q2;
    int64_t dPos = 0;
    std::complex<double> sa{0, 0};
    double sp1 = 0, sp2 = 0;
    int runLen = 0;
    bool armed = true;
    int64_t warm = 0;                    // from here on the window holds only samples of this stretch
    int64_t quietUntil = 0;
    std::deque<Cand> cands;
    // the training symbol of each width in time (planar) and its spectrum
    struct Train { std::vector<float> re, im, spec; double energy = 0; };
    std::array<Train, kNumWidths> train;

    Impl(HalowChain& s, double in, double ri, const std::vector<int>& w, double hz)
        : self(s), inRate(in), Ri(ri), S((int)std::lround(ri / 4e6)), N(128 * S), lag(32 * S), kW(96 * S), kRunMin(64 * S), delta(8 * S), back(520 * S), widths(w), dm(128 * S) {
        for (int x : w) {
            const bool w1 = x == W1;
            trainLen = std::max(trainLen, (128 - 150) * (int64_t)S + trainAt(x) + (w1 ? 3 * (N + N / 4) : N) + N);
            Train& t = train[(size_t)x];
            std::vector<cf32> l((size_t)N);
            ltfTime(x, l.data());
            for (const cf32& v : l) { t.re.push_back(v.real()); t.im.push_back(v.imag()); t.energy += std::norm(v); }
            t.spec.resize((size_t)N);
            ltfSpectrum(x, t.spec.data());
        }
        direct = std::fabs(inRate - Ri) < 1.0;
        if (!direct) rs.configure(inRate, Ri, 8);   // 8 lobes: about 55 dB of rejection at half the cost of the 16 lobe filter
        mix = hz != 0;
        lo.set(hz / inRate);
    }

    // from the start of the STF to the first training symbol looked for
    int64_t trainAt(int w) const { return info(w).stfSamples + (w == W1 ? N / 4 : N / 2); }
    int64_t chainPos(int64_t in) const { return (int64_t)std::llround((double)in * Ri / inRate); }

    void look(int64_t from, int64_t to) {
        if (!todo.empty() && from <= todo.back().to) todo.back().to = std::max(todo.back().to, to);
        else todo.push_back({from, to});
    }

    void run(const cf32* x, int64_t x0, int64_t end) {
        const int64_t piece = std::max<int64_t>(256, (int64_t)(128e-6 * inRate));
        for (;;) {
            if (!on) {
                if (todo.empty()) break;
                if (todo.front().from > fed || fed < x0) restart(std::max(todo.front().from, x0));
                on = true;
            }
            if (todo.empty() && cands.empty()) { on = false; continue; }
            if (fed >= end) break;
            const size_t n = (size_t)std::min(piece, end - fed);
            take(x + (fed - x0), n);
            detect();
            process();
        }
    }

    // A new stretch of input: the chain starts from silence there.
    void restart(int64_t from) {
        fed = from;
        buf.clear();
        base = g = dPos = chainPos(from);
        rs.reset();
        resetSums();
        armed = from == 0;               // what repeats from the first sample of a stretch on is a carrier: the stretch starts before the training field
        warm = base + kW + lag;
    }
    void resetSums() { sa = 0; sp1 = sp2 = 0; runLen = 0; warm = 0; }

    // Mixes n input samples to 0 Hz and brings them to the chain rate.
    void take(const cf32* x, size_t n) {
        if (mix) { mixed.resize(n); lo.run(x, n, fed, mixed.data()); x = mixed.data(); }
        fed += (int64_t)n;
        if (direct) buf.insert(buf.end(), x, x + n); else rs.process(x, n, buf);
        g = base + (int64_t)buf.size();
    }

    // ---------------------------------------------------------------- detector

    // The stretches asked for, as far as their samples are in; nothing starts inside a frame that is being received
    void detect() {
        while (!todo.empty()) {
            const int64_t to = chainPos(todo.front().to);
            const int64_t from = chainPos(todo.front().from), a = std::max<int64_t>({dPos, from, quietUntil - (int64_t)4 * kRunMin}), b = std::min(g, to);
            if (a > dPos) { dPos = std::min(a, g); resetSums(); armed = a > from; }
            if (dPos < b) detect(dPos, b);
            if (dPos < to && quietUntil - 4LL * kRunMin < to) break;
            todo.pop_front();
        }
    }

    // The samples a .. b - 1: lag products and powers in one pass (which vectorises), then the sliding window sums and the threshold in a second
    void detect(int64_t a, int64_t b) {
        const size_t W = (size_t)kW, L = (size_t)lag;
        const size_t i1 = (size_t)(b - base), ia = (size_t)(a - base), i0 = ia > W ? ia - W : 0;   // from one window before
        pRe.resize(i1 - i0); pIm.resize(i1 - i0); q1.resize(i1 - i0); q2.resize(i1 - i0);
        for (size_t i = i0; i < std::min(L, i1); i++) { pRe[i - i0] = pIm[i - i0] = q2[i - i0] = 0; q1[i - i0] = std::norm(buf[i]); }   // before the first lag: nothing to correlate with
        const float* y = reinterpret_cast<const float*>(buf.data());
        for (size_t i = std::max(i0, L); i < i1; i++) {
            const float yr = y[2 * i], yi = y[2 * i + 1], zr = y[2 * (i - L)], zi = y[2 * (i - L) + 1];
            pRe[i - i0] = yr * zr + yi * zi; pIm[i - i0] = yi * zr - yr * zi; q1[i - i0] = yr * yr + yi * yi; q2[i - i0] = zr * zr + zi * zi;
        }
        if (sp1 == 0 && sp2 == 0) for (size_t k = 0; k < ia - i0; k++) { sa += std::complex<double>(pRe[k], pIm[k]); sp1 += q1[k]; sp2 += q2[k]; }   // the first window
        for (size_t i = ia; i < i1; i++) {
            const size_t k = i - i0;
            double dr = pRe[k], di = pIm[k], d1 = q1[k], d2 = q2[k];
            if (k >= W) { dr -= pRe[k - W]; di -= pIm[k - W]; d1 -= q1[k - W]; d2 -= q2[k - W]; }
            sa += std::complex<double>(dr, di); sp1 += d1; sp2 += d2;
            // |sum| / sqrt(p1 p2) > thr, written with squares: no square root per sample
            const double a2 = std::norm(sa), pp = sp1 * sp2 + 1e-30;
            if (a2 > (double)kThr * kThr * pp && sp1 > 1e-8) runLen++; else runLen = 0;
            const int64_t nAbs = base + (int64_t)i;
            if (a2 < 0.09 * pp && nAbs >= warm) armed = true;
            if (armed && runLen >= kRunMin && nAbs >= quietUntil) {
                armed = false;
                st.preambles++;
                if (cands.size() >= 8) continue;   // noise looks like STF forever; unbounded candidates blew the heap on Start
                std::complex<double> s(0, 0);
                for (size_t j = 0; j < (size_t)(64 * S) && j <= k; j++) s += std::complex<double>(pRe[k - j], pIm[k - j]);
                Cand c;
                c.fire = nAbs;
                c.cfo = std::arg(s) * Ri / (2 * kPi * lag);
                cands.push_back(c);
            }
        }
        dPos = b;
    }

    // ---------------------------------------------------------------- the working segment

    // the samples s0 .. end of the buffer, rotated by -cfo; false when they are not all there (or too many)
    bool makeSeg(Seg& s, int64_t s0, int64_t end, double cfo) const {
        if (s0 < base || end > g || end <= s0) return false;
        if (end - s0 > 131072LL * S) return false;   // a waiting candidate must not copy the whole buffer
        s.s0 = s0;
        s.x.resize((size_t)(end - s0));
        Turner t;
        t.set(cfo / Ri);
        t.run(buf.data() + (s0 - base), s.x.size(), 0, s.x.data());
        return true;
    }

    // geometry (clause 23.3.8): symbol starts counted from the first long training symbol b1 (at 1 MHz b1 is the FFT window of the first LTF symbol)
    int64_t sigStart(int w, int64_t b1) const { const int full = N + N / 4; return w == W1 ? b1 - N / 4 + 4LL * full : b1 + 2LL * N; }
    int64_t dataStart(const Sig& s, int64_t b1) const { return sigStart(s.w, b1) + (int64_t)(info(s.w).sigSyms + extraSyms(s.pre, s.nsts)) * (N + N / 4); }
    int nsymOf(const Sig& s) const { return s.ndp ? 0 : s.agg ? s.len : dataSymbols(s.w, s.mcs, s.len, s.nss(), s.stbc); }
    int64_t frameEnd(const Sig& s, int64_t b1) const { return dataStart(s, b1) + (int64_t)nsymOf(s) * symLen(s.w, s.sgi); }

    // ---------------------------------------------------------------- one candidate

    // 0 failed (drop it), 1 done, 2 wait for more samples
    int tryCand(Cand& c) {
        if (c.stage == 0) {
            if (g < c.fire + trainLen + 8) return 2;
            if (!matchTraining(c)) { st.sigBad++; return 0; }
            c.stage = 1;
            c.needEnd = 0;
            for (const Hyp& h : c.hyps) c.needEnd = std::max(c.needEnd, sigStart(h.w, h.b1) + (int64_t)info(h.w).sigSyms * (N + N / 4) + 16);
        }
        if (c.stage == 1) {
            if (g < c.needEnd) return 2;
            Seg seg;
            if (!makeSeg(seg, std::max(base, c.fire - back), c.needEnd, c.cfo)) return 0;
            for (const Hyp& h : c.hyps) { Seg work = seg; if (sigAttempt(c, work, h.w, h.b1)) break; }
            if (c.stage == 1) { st.sigBad++; return 0; }
            st.sigOk++;
            st.perWidth[c.w]++;
            quietUntil = std::max(quietUntil, std::min<int64_t>(frameEnd(c.sig, c.b1), c.b1 + 400000LL * S));
        }
        return decodeData(c);
    }

    // The long training symbols of every width around where they should be: c.hyps, false when none matches
    bool matchTraining(Cand& c) const {
        const int64_t s0 = std::max(base, c.fire - back);
        Seg seg;
        if (!makeSeg(seg, s0, c.fire + trainLen + 8, c.cfo)) return false;
        const int64_t len = (int64_t)seg.x.size();
        std::vector<float> xr((size_t)len), xi((size_t)len);
        for (size_t i = 0; i < (size_t)len; i++) { xr[i] = seg.x[i].real(); xi[i] = seg.x[i].imag(); }
        std::vector<Hyp>& hyps = c.hyps;
        // The detector fires about 109 samples (x S) after the STF starts, give or take 6 on a strong signal: every width is searched +-40 (x S) around that;
        // only when none of them gives a clear match (the training field of the right width scores 0.7 and up, a neighbour's 0.27) the wide window of a weak signal's
        // jittering detection (-150 centre, +-128) is searched too.
        const int64_t first = c.fire - 278LL * S;   // of the wide window, relative to trainAt; the narrow one lies inside it
        std::vector<float> m[kNumWidths];
        for (int pass = 0; pass < 2; pass++) {
            if (pass == 1 && (!hyps.empty() && hyps.front().q >= 0.6)) break;
            for (int w : widths) {
                if (!(mask >> w & 1)) continue;
                const Train& t = train[(size_t)w];
                const int ltag = w == W1 ? N + N / 4 : N, K = w == W1 ? 4 : 2;
                const int64_t mid = c.fire + trainAt(w) - (pass == 0 ? 109LL : 150LL) * S, side = (pass == 0 ? 40LL : 128LL) * S;
                std::vector<float>& mw = m[w];
                if (mw.empty()) mw.assign((size_t)(256 * S + 1), -1.f);
                float bestM = 0; int64_t bestB = -1;
                auto look = [&](int64_t b) {
                    const int64_t r = b - s0;
                    if (r < 0 || r + (int64_t)(K - 1) * ltag + N > len) return;
                    float& v = mw[(size_t)(b - trainAt(w) - first)];
                    if (v < 0) {
                        v = 0;
                        for (int k = 0; k < K; k++) v += trainMatch(xr.data() + r + (int64_t)k * ltag, xi.data() + r + (int64_t)k * ltag, t.re.data(), t.im.data(), N);
                    }
                    if (v > bestM) { bestM = v; bestB = b; }
                };
                // 1 and 2 MHz channels are sampled 4 and 2 times as fast as they need: every other position, then the ones beside the best
                const int step = w == W1 || w == W2 ? 2 : 1;
                for (int64_t b = mid - side; b <= mid + side; b += step) look(b);
                if (step > 1 && bestB >= 0) { const int64_t at = bestB; if (at > mid - side) look(at - 1); if (at < mid + side) look(at + 1); }
                if (bestB < 0) continue;
                double eW = 0;
                const cf32* p = seg.x.data() + (bestB - s0);
                for (int k = 0; k < K; k++) for (int i = 0; i < N; i++) eW += std::norm(p[(int64_t)k * ltag + i]);
                const double q = bestM / std::sqrt(t.energy * eW / K + 1e-30) / K;
                if (!(q > 0.4)) continue;   // a weaker match is another width's training field or noise
                bool have = false;          // keep the better match per width
                for (Hyp& h : hyps) if (h.w == w) { have = true; if (q > h.q) h = {w, bestB, q}; }
                if (!have) hyps.push_back({w, bestB, q});
            }
            std::sort(hyps.begin(), hyps.end(), [](const Hyp& a, const Hyp& b) { return a.q > b.q; });
        }
        return !hyps.empty();
    }

    // the data field: one spatial stream of BCC is decoded; everything else is reported from the SIG field
    int decodeData(Cand& c) {
        const Sig& sg = c.sig;
        const WidthInfo& wi = info(c.w);
        HalowEvent ev;
        ev.sig = sg; ev.cfoHz = c.cfoTotal; ev.rssi = c.rssi; ev.snrDb = c.snr;
        const int nss = sg.nss();
        const char* why = sg.ndp ? "NDP" : sg.stbc ? "STBC" : nss > 1 ? "spatial streams" : sg.ldpc ? "LDPC" : sg.agg ? "A-MPDU" : (sg.len < 1 ? "empty" : "");
        if (why[0]) { ev.why = why; if (self.onEvent) self.onEvent(ev); return 1; }
        const int nsym = nsymOf(sg);
        if (nsym <= 0 || nsym > 1024) { ev.why = "length"; if (self.onEvent) self.onEvent(ev); return 1; }
        const int sl = symLen(c.w, sg.sgi), giD = sg.sgi ? N / 8 : N / 4;
        const int64_t d0 = dataStart(sg, c.b1);
        c.needEnd = d0 + (int64_t)nsym * sl + 8;
        if (g < c.needEnd) return 2;
        Seg seg;
        if (!makeSeg(seg, c.s0, c.needEnd, c.cfoTotal)) return 0;
        std::vector<cf32> H = c.H;
        if (sg.pre == PreLong) {   // the long preamble's data is sent through the D-LTF's channel (beamforming): read it from there
            const int64_t at = sigStart(c.w, c.b1) + (int64_t)(wi.sigSyms + 1) * (N + N / 4) + N / 4 - delta - c.s0;
            if (at < 0 || at + N > (int64_t)seg.x.size()) return 0;
            std::vector<cf32> Y((size_t)N);
            const std::vector<float>& lt = train[(size_t)c.w].spec;
            dm.fftWin(seg.x.data() + at, Y.data());
            for (int t = 0; t < N; t++) H[(size_t)t] = lt[(size_t)t] != 0.f ? Y[(size_t)t] * lt[(size_t)t] : cf32(0, 0);
        }
        const int polBase = wi.sigSyms + (sg.pre == PreLong ? 1 : 0);
        std::vector<float> coded, nvv;
        std::vector<cf32> z;
        for (int j = 0; j < nsym; j++) {
            const int64_t at = d0 + (int64_t)j * sl + giD - delta - c.s0;
            if (at < 0 || at + N > (int64_t)seg.x.size()) { st.dataBad++; return 1; }
            if (!dm.dataSym(seg.x.data() + at, wi.data, polBase + j, H.data(), c.sigma2, z, nvv)) { st.dataBad++; return 1; }
            symbolLlr(z, nvv, wi, sg.mcs, coded);
        }
        if (!decodeDataField(coded, c.w, sg.mcs, nsym, sg.len, ev.psdu)) { st.dataBad++; return 1; }
        ev.psduValid = true;
        if (self.onEvent) self.onEvent(ev);
        return 1;
    }

    // the long training symbols at b1: residual offset, channel, SIG field of each preamble type; true when a SIG field passed
    bool sigAttempt(Cand& c, Seg& seg, int w, int64_t b1) {
        const WidthInfo& wi = info(w);
        const bool w1 = w == W1;
        const int full = N + N / 4;
        const int ltag = w1 ? full : N, K = w1 ? 4 : 2;
        const int64_t r1 = b1 - seg.s0 - delta;
        if (r1 < 0) return false;
        const int64_t sigWin = r1 + (w1 ? 4LL * full : 2LL * N + N / 4);
        const int64_t endSig = sigWin + (int64_t)(wi.sigSyms - 1) * full + N;
        if (endSig + 8 > (int64_t)seg.x.size()) return false;
        if (r1 + (int64_t)(K - 1) * ltag + N > (int64_t)seg.x.size()) return false;
        const std::vector<float>& lt = train[(size_t)w].spec;
        // residual carrier offset from the repeats of the training symbol
        std::vector<std::vector<cf32>> Y((size_t)K, std::vector<cf32>((size_t)N));
        for (int k = 0; k < K; k++) dm.fftWin(seg.x.data() + r1 + (int64_t)k * ltag, Y[(size_t)k].data());
        std::complex<double> d(0, 0);
        for (int k = 0; k + 1 < K; k++) for (int t = 0; t < N; t++) if (lt[(size_t)t] != 0.f) { const cf32 z = Y[(size_t)k + 1][(size_t)t] * std::conj(Y[(size_t)k][(size_t)t]); d += std::complex<double>(z.real(), z.imag()); }
        const double fres = std::arg(d) * Ri / (2 * kPi * ltag);
        {
            Turner t;
            t.set(fres / Ri);
            t.run(seg.x.data(), seg.x.size(), 0, seg.x.data());
        }
        for (int k = 0; k < K; k++) dm.fftWin(seg.x.data() + r1 + (int64_t)k * ltag, Y[(size_t)k].data());
        std::vector<cf32> H((size_t)N, cf32(0, 0));
        double dev = 0; int dn = 0;
        for (int t = 0; t < N; t++) {
            if (lt[(size_t)t] == 0.f) continue;
            cf32 s(0, 0);
            for (int k = 0; k < K; k++) s += Y[(size_t)k][(size_t)t];
            s *= 1.f / (float)K;
            H[(size_t)t] = s * lt[(size_t)t];   // lt = +-1: the same as dividing
            for (int k = 0; k < K; k++) { dev += std::norm(Y[(size_t)k][(size_t)t] - s); dn++; }
        }
        const float sigma2 = dn ? (float)(dev / dn * K / std::max(1, K - 1)) : 1e-9f;   // noise power of one tone, from the spread of the repeats
        // SIG field: the soft bits of every symbol for BPSK and for QBPSK, then each preamble's reading
        std::vector<std::vector<float>> re((size_t)wi.sigSyms), im((size_t)wi.sigSyms);
        double nsum = 0; int ncnt = 0;
        for (int j = 0; j < wi.sigSyms; j++)
            if (!dm.sigSym(seg.x.data() + sigWin + (int64_t)j * full, wi.sig, j, H.data(), re[(size_t)j], im[(size_t)j], nsum, ncnt)) return false;
        Sig sg;
        bool ok = false;
        // S1G_LONG rotates the second SIG-A symbol by 90 degrees (QBPSK): whichever axis carries the energy of that symbol tells the preamble type
        int preGuess = Pre1M;
        if (!w1) {
            double eRe = 0, eIm = 0;
            for (float v : re[1]) eRe += std::fabs(v);
            for (float v : im[1]) eIm += std::fabs(v);
            preGuess = eIm > eRe ? PreLong : PreShort;
        }
        for (int pre : {preGuess}) {
            std::vector<float> coded;
            for (int j = 0; j < wi.sigSyms; j++) {
                const std::vector<float>& v = (pre == PreLong && j == 1) ? im[(size_t)j] : re[(size_t)j];
                std::vector<float> raw((size_t)wi.sigNcbps);
                for (int k = 0; k < wi.sigNcbps; k++) raw[(size_t)k] = v[(size_t)interleave(wi.sigNcol, wi.sigNrow, k)];
                if (w1) for (int i = 0; i < wi.sigNcbps / 2; i++) coded.push_back(raw[(size_t)i] + raw[(size_t)(i + wi.sigNcbps / 2)]);
                else coded.insert(coded.end(), raw.begin(), raw.end());
            }
            const std::vector<uint8_t> bits = viterbi(coded);
            if ((int)bits.size() < wi.sigInfoBits || !parseSig(bits.data(), w, sg, pre)) continue;
            ok = true;
            break;
        }
        if (!ok) return false;
        c.stage = 2; c.w = w; c.b1 = b1; c.sig = sg; c.H = H; c.sigma2 = sigma2;
        c.s0 = seg.s0; c.cfoTotal = c.cfo + fres;
        double pw = 0; const int64_t n0 = r1 + delta, n1 = std::min<int64_t>((int64_t)seg.x.size(), n0 + 256LL * S);
        for (int64_t i = n0; i < n1; i++) pw += std::norm(seg.x[(size_t)i]);
        c.rssi = (float)(10 * std::log10(pw / std::max<int64_t>(1, n1 - n0) + 1e-20));
        const double noise = ncnt ? nsum / ncnt : 1;
        c.snr = (float)std::max(0.0, std::min(40.0, -10 * std::log10(noise + 1e-6)));
        return true;
    }

    // ---------------------------------------------------------------- feed side

    // Works the waiting candidates (a candidate waits until its samples are in) and drops samples nobody needs any more.
    void process() {
        while (!cands.empty()) {
            Cand& c = cands.front();
            if (c.fire < quietUntil && c.stage < 2) { cands.pop_front(); continue; }
            const int r = tryCand(c);
            if (r == 2) break;
            cands.pop_front();
        }
        // keep the buffer short
        int64_t keep = std::min<int64_t>(g - (int64_t)16384 * S, dPos - kW - lag);
        if (!cands.empty()) keep = std::min(keep, cands.front().stage < 2 ? cands.front().fire - back - 8 : cands.front().s0);
        if (keep > base && keep - base > 262144LL * S) {
            size_t drop = (size_t)(keep - base - 16384LL * S);
            if (drop > buf.size()) drop = buf.size();
            if (drop) {
                buf.erase(buf.begin(), buf.begin() + (ptrdiff_t)drop);
                base += (int64_t)drop;
            }
        }
        while (cands.size() > 8) cands.pop_front();
    }
};

HalowChain::HalowChain(double inRate, double chainRate, const std::vector<int>& widths, double hz) : p_(std::make_unique<Impl>(*this, inRate, chainRate, widths, hz)) {}
HalowChain::~HalowChain() = default;
void HalowChain::setWidthMask(int mask) { p_->mask = mask; }
void HalowChain::look(int64_t from, int64_t to) { p_->look(from, to); }
void HalowChain::run(const cf32* x, int64_t base, int64_t end) { p_->run(x, base, end); }
const HalowChain::Stats& HalowChain::stats() const { return p_->st; }

} // namespace dect2
