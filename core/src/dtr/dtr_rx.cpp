// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola DTR hop follower (see dtr_rx.h). Sine-window FFT frames with 50% overlap (the window squared sums to one, so the energy of a burst adds up linearly
// over frames); every FFT bin belongs to the nearest grid channel; a channel's power is the mean of its bins. Floor: follows down fast, up slowly, only while
// the channel is quiet. A burst starts 10 dB over the floor and ends below 6 dB for two frames. Burst length = energy / plateau power (corrects the edge frames).
// A level that stays up for 2 s is no hop: it becomes the channel's floor, and the floor from before is kept below it. Two frames down at the kept one (the end of
// a burst by the same rule) and it counts again, so traffic right behind a long level is found. A raised floor is the mean of the level while that level fades.
// Cost: the FFT is the one channelizer of all 500 channels; the test of the quiet channels and their floors is one vector loop over the channel powers, and only
// a channel with a burst on it is looked at by itself (its spectrum moments, its frame powers).
#include "dect2/dtr/dtr_rx.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/dsp/simd.h"
#include "dtr_fft.h"
#include <algorithm>
#include <cmath>
#include <deque>

namespace dect2 {

namespace {
constexpr float kOn = 10.0f, kOff = 3.98107171f;      // a burst starts 10 dB over the floor and ends below 6 dB
constexpr float kSpill = 4.0f;                        // a neighbour channel this many times stronger: its spill, not a burst
constexpr float kFloorDown = 0.3f, kFloorUp = 0.002f, kTiny = 1e-20f;
constexpr float kMaxSample = 1e8f;                    // samples beyond this (and values that are not a number) are broken and count as zero
constexpr int kNoiseEvery = 16;                       // frames between two readings of the floors for the noise level shown
constexpr float kDip = 0.125f;                        // a level that falls this far below its mean is a fading one (noise does not)
constexpr int kHang = 2, kKeep = 300, kMapKeep = 600, kMinBursts = 6, kMinChannels = 3;
constexpr double kMaxBurstSec = 2.0, kCalmSec = 2.0, kActiveSec = 3.0;

struct Burst { double t0 = 0, dur = 0, db = 0, offHz = 0, rmsHz = 0; int ch = 0; };

enum Hold : int { kIdle = 0, kBurst = 1, kUnused = 2 };   // a channel waits for a burst, has one, or is not in the capture

// Interleaved samples to split arrays, the broken ones as zero
DECT2_SIMD_BODY void splitBody(const float* __restrict x, float* __restrict re, float* __restrict im, size_t n) {
    for (size_t i = 0; i < n; i++) {
        const float a = x[2 * i], b = x[2 * i + 1];
        const bool ok = ((int)(std::fabs(a) <= kMaxSample) & (int)(std::fabs(b) <= kMaxSample)) != 0;   // && would keep the loop from being vectorised
        re[i] = ok ? a : 0.f; im[i] = ok ? b : 0.f;
    }
}
DECT2_AVX2_DISPATCH(void, split, (const float* __restrict x, float* __restrict re, float* __restrict im, size_t n), (x, re, im, n))

DECT2_SIMD_BODY void windowBody(const float* __restrict w, const float* __restrict a, float* __restrict o, size_t n) {
    for (size_t i = 0; i < n; i++) o[i] = a[i] * w[i];
}
DECT2_AVX2_DISPATCH(void, window, (const float* __restrict w, const float* __restrict a, float* __restrict o, size_t n), (w, a, o, n))

// What the watch of the channels keeps of them, one value per channel
struct Watch {
    std::vector<float> floor, base, level;     // the floor; the one from before it was raised (0: it was not); the mean of the level that raised it
    std::vector<int> hold, up, low, calm;      // Hold; a burst starts here; frames in a row down at the base; frames since the raised level last dipped
};
enum Seen : int { kStart = 1, kDown = 2 };     // a burst starts on some channel; the level of some raised channel is gone

// One frame of the channels: up[m] = a burst starts here; otherwise the floor of a waiting channel follows. p[-1] and p[n] exist. Returns what was seen.
DECT2_SIMD_BODY int watchBody(const float* __restrict p, float* __restrict fl, const float* __restrict base, float* __restrict level, const int* __restrict hold,
                              int* __restrict up, int* __restrict low, int* __restrict calm, int calmLen, int n) {
    int any = 0, down = 0;
    for (int m = 0; m < n; m++) {
        const float P = p[m], f = fl[m], v = level[m], b = base[m], lim = kSpill * P;
        const int wait = hold[m] == kIdle;
        const int u = wait & (int)(P >= kOn * f) & (int)(p[m - 1] <= lim) & (int)(p[m + 1] <= lim);
        const int l = (low[m] + 1) & -(int)(P < kOff * b);         // masks: with branches here the loop is not vectorised
        const int c = std::min(calm[m] + 1, calmLen) & -(int)(P >= kDip * v);
        const int follow = wait & (u ^ 1);
        const float mean = v + kFloorUp * (P - v);
        float g = f + (P < f ? kFloorDown : kFloorUp) * (P - f);
        const int fades = (int)(b > 0.f) & (int)(c < calmLen);
        g = fades ? mean : g;
        g = g < kTiny ? kTiny : g;
        fl[m] = follow ? g : f; level[m] = follow ? mean : v;
        up[m] = u; low[m] = l; calm[m] = c;
        any |= u; down |= (int)(l >= kHang);
    }
    return any * kStart | down * kDown;
}
DECT2_AVX2_DISPATCH(int, watch, (const float* __restrict p, float* __restrict fl, const float* __restrict base, float* __restrict level, const int* __restrict hold,
                                 int* __restrict up, int* __restrict low, int* __restrict calm, int calmLen, int n), (p, fl, base, level, hold, up, low, calm, calmLen, n))

} // namespace

struct DtrReceiver::Impl {
    struct Chan {
        int lo = 0, hi = 0;            // its bins, in order of frequency
        int hang = 0;
        int busy = 0;                  // frames with the level up, over the pauses a neighbour's spill makes
        uint64_t cutAt = 0;            // the frame in which such a spill ended the last burst while the level stayed up (0: it went down)
        double t0 = 0;                 // start of the first frame's owned interval
        std::vector<float> pw;         // frame powers over the floor during the burst
        double sumP = 0, sumPf = 0, sumPf2 = 0;
        int lastOn = 0;
        std::vector<float> under;      // the floors from before it was raised, the last one is Watch::base
    };
    double fs = 0, dial = 915e6, offset = 0, hopSec = 0;
    size_t N = 0, H = 0;               // frame length, half of it (the step)
    dtr::PowerFft fft;
    bool isReady = false;
    std::vector<float> win;
    std::vector<float> hopRe[2], hopIm[2];   // the last half frame and the one being filled (cur)
    bool hopHole[2] = {};              // it has a stretch of zeros: a dropout, or before the first sample
    int cur = 0, hops = 0;             // hops: half frames since the start or the last retune, up to 2
    size_t fill = 0;
    std::vector<float> fr, fi, pw;     // the frame; its powers, bin b (in order of frequency) at pw[at[b]]
    std::vector<int> at;
    uint64_t samples = 0, frames = 0;
    std::vector<float> binOff;         // bin (in order of frequency) -> frequency from its channel's nominal centre
    std::vector<Chan> ch;
    std::vector<float> chPw = std::vector<float>(kDtrChannels + 2, 0.f);   // chPw[m + 1]: power of channel m
    Watch w;
    bool haveFloor = false;
    int nOn = 0;                       // channels with a burst on them
    std::deque<Burst> hs[kDtrHopsets];
    uint64_t nBursts[kDtrHopsets] = {}, ok = 0, bad = 0;
    std::vector<std::vector<int>> order = std::vector<std::vector<int>>(kDtrHopsets);
    std::vector<std::vector<bool>> seenCh = std::vector<std::vector<bool>>(kDtrHopsets, std::vector<bool>(kDtrPerHopset, false));
    std::deque<DtrBurstPt> map;
    std::deque<double> offs;
    double lastEndT[kDtrHopsets];
    double noiseAcc = 0; uint64_t noiseN = 0; int sinceNoise = 0;
    // cached period scan
    double cPeriod[kDtrHopsets] = {}, cCoh[kDtrHopsets] = {};
    uint64_t cAt[kDtrHopsets] = {}; double cAtT[kDtrHopsets] = {};
    bool cDone[kDtrHopsets] = {};
    int covered = 0;
    double covLo = 0, covHi = 0;
    std::function<void(const std::string&)> log;

    Impl() {
        for (double& d : lastEndT) d = -1e9;
        for (auto* v : {&w.floor, &w.base, &w.level}) v->assign(kDtrChannels, 0.f);
        for (auto* v : {&w.up, &w.low, &w.calm}) v->assign(kDtrChannels, 0);
        w.hold.assign(kDtrChannels, kUnused);
    }

    void configure(double rate) {
        fs = rate; isReady = false;
        if (!(fs >= dtrTuning().minSampleRate - 1)) return;
        N = 64; while ((double)N < fs / 5000.0 && N < 8192) N <<= 1;
        fft.init((int)N);
        H = N / 2;
        hopSec = (double)(N / 2) / fs;
        win.resize(N);
        for (size_t i = 0; i < N; i++) win[i] = (float)std::sin(M_PI * ((double)i + 0.5) / (double)N);
        for (int i = 0; i < 2; i++) { hopRe[i].assign(H, 0.f); hopIm[i].assign(H, 0.f); }
        fr.assign(N, 0.f); fi.assign(N, 0.f); pw.assign(N, 0.f); at.resize(N);
        for (size_t b = 0; b < N; b++) at[b] = fft.at((int)((b + H) % N));
        isReady = true;
        rebuild();
        resetState();
    }
    // The channels in the capture. The input starts afresh: no frame mixes samples from before and after a retune
    void rebuild() {
        if (!isReady) return;
        restart();
        const double base = dial - offset;                  // the frequency of 0 Hz of the input
        ch.assign(kDtrChannels, Chan());
        std::vector<bool> inSpan(kDtrChannels, false);
        covered = 0; covLo = 1e18; covHi = 0;
        for (int m = 0; m < kDtrChannels; m++) {
            const double rel = dtrChannelHz(m) - base;
            if (std::fabs(rel) + 25e3 <= 0.45 * fs) {
                inSpan[m] = true; covered++;
                covLo = std::min(covLo, dtrChannelHz(m) - 25e3); covHi = std::max(covHi, dtrChannelHz(m) + 25e3);
            }
        }
        if (!covered) covLo = covHi = 0;
        binOff.assign(N, 0.f);
        const double binHz = fs / (double)N;
        for (size_t k = 0; k < N; k++) {
            const double f = ((double)k - (double)H) * binHz + base;
            const double c = std::round((f - kDtrFirstHz) / kDtrStepHz);
            if (!(c >= 0 && c < kDtrChannels) || !inSpan[(size_t)c]) continue;
            const int m = (int)c;
            if (ch[m].hi == 0) ch[m].lo = (int)k;
            ch[m].hi = (int)k + 1; binOff[k] = (float)(f - dtrChannelHz(m));
        }
        std::fill(chPw.begin(), chPw.end(), 0.f);
        for (int m = 0; m < kDtrChannels; m++) w.hold[m] = ch[m].hi - ch[m].lo >= 2 ? kIdle : kUnused;
    }
    // Forgets the input and what the channels do now; the results stay
    void restart() {
        fill = 0; hops = 0; cur = 0; haveFloor = false; nOn = 0;
        noiseAcc = 0; noiseN = 0; sinceNoise = 0;
        for (Chan& c : ch) { Chan k; k.lo = c.lo; k.hi = c.hi; c = std::move(k); }      // only its bins stay
        for (auto* v : {&w.base, &w.level}) std::fill(v->begin(), v->end(), 0.f);
        for (auto* v : {&w.low, &w.calm}) std::fill(v->begin(), v->end(), 0);
        for (int& h : w.hold) if (h == kBurst) h = kIdle;
    }
    void resetState() {
        samples = 0; frames = 0;
        restart();
        clearAll();
    }
    void clearAll() {
        for (int h = 0; h < kDtrHopsets; h++) {
            hs[h].clear(); nBursts[h] = 0; order[h].clear(); seenCh[h].assign(kDtrPerHopset, false);
            lastEndT[h] = -1e9; cDone[h] = false; cPeriod[h] = cCoh[h] = 0; cAt[h] = 0; cAtT[h] = 0;
        }
        ok = bad = 0; map.clear(); offs.clear(); noiseAcc = 0; noiseN = 0; sinceNoise = 0;
    }

    void feed(const cf32* x, size_t n) {
        if (!isReady) return;
        const DenormalsOff noDenormals;
        const float* v = reinterpret_cast<const float*>(x);
        while (n) {
            const size_t k = std::min(n, H - fill);
            split(v, hopRe[cur].data() + fill, hopIm[cur].data() + fill, k);
            v += 2 * k; n -= k; fill += k; samples += k;
            if (fill < H) return;
            fill = 0;
            hopHole[cur] = hasHole(hopRe[cur].data(), hopIm[cur].data());
            cur ^= 1;                                          // now the older half
            if (hops < 2) hops++;
            if (hops == 2) frame();
        }
    }
    // A stretch of zeros (of 1/16 frame, at least 64 samples). The first value that is not zero ends the look at a stretch: nearly free on a signal
    bool hasHole(const float* re, const float* im) const {
        const size_t len = std::min(H, std::max<size_t>(64, N / 16));
        for (size_t a = 0; a + len <= H; a += len) {
            size_t i = a;
            while (i < a + len && re[i] == 0.f && im[i] == 0.f) i++;
            if (i == a + len) return true;
        }
        return false;
    }

    void frame() {
        const int o = cur, y = cur ^ 1;                        // the older and the newer half
        const bool hole = hopHole[0] || hopHole[1];
        frames++;
        if (hole && !nOn) return;                              // no burst to end, and the floors must not follow a dropout
        window(win.data(), hopRe[o].data(), fr.data(), H); window(win.data() + H, hopRe[y].data(), fr.data() + H, H);
        window(win.data(), hopIm[o].data(), fi.data(), H); window(win.data() + H, hopIm[y].data(), fi.data() + H, H);
        fft.run(fr.data(), fi.data(), pw.data());
        for (int m = 0; m < kDtrChannels; m++) {
            const Chan& c = ch[m];
            if (c.hi == c.lo) continue;
            float s = 0; for (int k = c.lo; k < c.hi; k++) s += pw[at[k]];
            chPw[m + 1] = s / (float)(c.hi - c.lo);
        }
        int seen = 0;
        if (hole) std::fill(w.up.begin(), w.up.end(), 0);
        else {
            if (!haveFloor) { haveFloor = true; for (int m = 0; m < kDtrChannels; m++) w.floor[m] = std::max(chPw[m + 1], kTiny); }
            seen = watch(chPw.data() + 1, w.floor.data(), w.base.data(), w.level.data(), w.hold.data(), w.up.data(), w.low.data(), w.calm.data(),
                         (int)(kCalmSec / hopSec), kDtrChannels);
            if (sinceNoise == 0)
                for (int m = 0; m < kDtrChannels; m++) if (w.hold[m] == kIdle && !w.up[m]) { noiseAcc += 10 * std::log10((double)w.floor[m]); noiseN++; }
            sinceNoise = (sinceNoise + 1) % kNoiseEvery;
        }
        if (!seen && !nOn) return;
        const double tEnd = (double)samples / fs;
        const double owned0 = tEnd - 0.5 * (double)N / fs - 0.5 * hopSec;     // the interval this frame stands for
        for (int m = 0; m < kDtrChannels; m++) {
            if (w.hold[m] == kBurst) burstFrame(m);
            else if (w.up[m]) {
                Chan& c = ch[m];
                w.hold[m] = kBurst; nOn++;
                if (c.cutAt == 0 || (double)(frames - c.cutAt) * hopSec > 0.1) c.busy = 0;
                c.hang = 0; c.t0 = owned0; c.lastOn = 0; c.sumP = c.sumPf = c.sumPf2 = 0;
                c.pw.assign(1, chPw[m + 1] - w.floor[m]);
                addMoments(c);
            }
        }
        if (seen & kDown)
            for (int m = 0; m < kDtrChannels; m++) if (w.low[m] >= kHang && w.hold[m] == kIdle) lowerFloor(m);
    }
    // The level stayed up too long for a hop: from now on it is this channel's floor. Its median: neither a burst over it nor the bottom of a fade
    void raiseFloor(int m) {
        Chan& c = ch[m];
        std::vector<float> v;
        const size_t step = c.pw.size() / 256 + 1;
        for (size_t i = 0; i < c.pw.size(); i += step) v.push_back(c.pw[i]);
        std::nth_element(v.begin(), v.begin() + (ptrdiff_t)(v.size() / 2), v.end());
        c.under.push_back(w.floor[m]);
        w.base[m] = w.floor[m];
        w.floor[m] = w.level[m] = w.floor[m] + v[v.size() / 2];
        w.low[m] = w.calm[m] = 0;
        std::vector<float>().swap(c.pw);
        c.cutAt = 0;
    }
    // That level is gone: back to the floor from before it (a level can have come up on top of another one)
    void lowerFloor(int m) {
        Chan& c = ch[m];
        while (!c.under.empty() && chPw[m + 1] < kOff * c.under.back()) { w.floor[m] = w.level[m] = c.under.back(); c.under.pop_back(); }
        w.base[m] = c.under.empty() ? 0.f : c.under.back();
        w.low[m] = w.calm[m] = 0;
    }
    void addMoments(Chan& c) {
        for (int k = c.lo; k < c.hi; k++) { const double p = pw[at[k]], f = binOff[k]; c.sumP += p; c.sumPf += p * f; c.sumPf2 += p * f * f; }
    }
    void burstFrame(int m) {
        Chan& c = ch[m];
        const float P = chPw[m + 1], f = w.floor[m];
        // spill from a much stronger neighbour channel (an off-grid transmitter leaks into the next 50 kHz) is not a burst of this channel
        const bool spill = chPw[m] > kSpill * P || chPw[m + 2] > kSpill * P;
        c.pw.push_back(std::max(P - f, 0.f));
        if ((double)++c.busy * hopSec > kMaxBurstSec) {     // a steady carrier (or more gain), not a hop: from now on it is this channel's floor
            raiseFloor(m);
            w.hold[m] = kIdle; nOn--; bad++;
            return;
        }
        if (P >= kOff * f && !spill) { c.hang = 0; c.lastOn = (int)c.pw.size() - 1; addMoments(c); }
        else if (++c.hang >= kHang) { c.cutAt = P >= kOff * f ? frames : 0; endBurst(m, f); }
    }

    void endBurst(int m, double floor) {
        Chan& c = ch[m];
        w.hold[m] = kIdle; nOn--;
        const int nf = c.lastOn + 1;
        std::vector<float> p(c.pw.begin(), c.pw.begin() + nf);
        c.pw.clear();
        if (nf < 2) { bad++; return; }
        std::vector<double> sorted(p.begin(), p.end());
        const double plateau = std::max(nf >= 3 ? dsp::upperMedian(sorted) : *std::max_element(p.begin(), p.end()), 1e-20);
        double e = 0; for (float v : p) e += v;
        double dur = std::min((double)nf, e / plateau) * hopSec;
        if (dur > kMaxBurstSec) { bad++; return; }
        Burst b;
        b.ch = m; b.dur = dur;
        const double firstFrac = std::clamp((double)p[0] / plateau, 0.0, 1.0);
        b.t0 = c.t0 + hopSec * (1.0 - firstFrac);
        b.db = 10 * std::log10(std::max(plateau, 1e-20) / std::max(floor, 1e-20) + 1.0);
        const double cen = c.sumPf / std::max(c.sumP, 1e-30);
        b.offHz = cen;
        b.rmsHz = std::sqrt(std::max(c.sumPf2 / std::max(c.sumP, 1e-30) - cen * cen, 0.0));
        const int h = dtrHopsetOf(m) - 1;
        hs[h].push_back(b); if ((int)hs[h].size() > kKeep) hs[h].pop_front();
        nBursts[h]++; ok++;
        order[h].push_back(dtrIndexInHopset(m)); if (order[h].size() > 64) order[h].erase(order[h].begin());
        seenCh[h][dtrIndexInHopset(m)] = true;
        lastEndT[h] = b.t0 + b.dur;
        offs.push_back(b.offHz); if (offs.size() > 400) offs.pop_front();
        DtrBurstPt pt; pt.tSec = (float)b.t0; pt.durMs = (float)(b.dur * 1e3); pt.db = (float)b.db; pt.ch = m;
        map.push_back(pt); if ((int)map.size() > kMapKeep) map.pop_front();
    }

    // the period the burst starts of one hopset fit: scan, take the longest period that scores near the best (shorter ones are its fractions), refine
    void scanPeriod(int h) {
        const size_t n = std::min<size_t>(hs[h].size(), 120);
        std::vector<double> t; for (size_t i = hs[h].size() - n; i < hs[h].size(); i++) t.push_back(hs[h][i].t0);
        cPeriod[h] = cCoh[h] = 0;
        if (n < 8) return;
        auto score = [&](double p) {
            double sc = 0, ss = 0;
            for (double v : t) { const double a = 2 * M_PI * v / p; sc += std::cos(a); ss += std::sin(a); }
            return std::sqrt(sc * sc + ss * ss) / (double)t.size();
        };
        const double pmin = std::max(3 * hopSec, 5e-4), pmax = 0.5;
        std::vector<double> ps, sc;
        for (double p = pmin; p <= pmax; p *= 1.0015) { ps.push_back(p); sc.push_back(score(p)); }
        const double best = *std::max_element(sc.begin(), sc.end());
        if (best < 0.5) return;
        int pick = -1;
        for (int i = (int)ps.size() - 2; i >= 1; i--)
            if (sc[i] >= 0.9 * best && sc[i] >= sc[i - 1] && sc[i] >= sc[i + 1]) { pick = i; break; }
        if (pick < 0) return;
        double bp = ps[pick], bs = sc[pick];
        for (double d = -0.003; d <= 0.003; d += 0.00005) { const double p = ps[pick] * (1 + d), s = score(p); if (s > bs) { bs = s; bp = p; } }
        cPeriod[h] = bp; cCoh[h] = bs;
    }

    bool telemetry(DtrTelemetry& o, uint64_t lastSeq) {
        const double now = (double)samples / std::max(fs, 1.0);
        o = DtrTelemetry();
        o.seq = frames + 1;
        o.timeSec = now; o.inputRate = fs; o.centreHz = dial;
        o.coverLoMhz = covLo / 1e6; o.coverHiMhz = covHi / 1e6; o.channelsCovered = covered;
        o.noiseDb = noiseN ? (float)(noiseAcc / (double)noiseN) : -120;
        o.blocksOk = ok; o.blocksBad = bad;
        {   std::vector<double> v(offs.begin(), offs.end()); o.freqOffsetHz = dsp::upperMedian(v); o.cfoHz = o.freqOffsetHz; }
        std::vector<int> act;
        for (int h = 0; h < kDtrHopsets; h++) {
            DtrHopsetInfo& r = o.hop[h];
            r.hopset = h + 1; r.bursts = nBursts[h];
            r.channelsSeen = (int)std::count(seenCh[h].begin(), seenCh[h].end(), true);
            r.order.assign(order[h].begin(), order[h].end());
            if (hs[h].empty()) continue;
            std::vector<double> d, l, w;
            for (const Burst& b : hs[h]) { d.push_back(b.dur); l.push_back(b.db); w.push_back(b.rmsHz); }
            r.dwellMs = dsp::upperMedian(d) * 1e3; r.levelDb = dsp::upperMedian(l);
            r.devEstHz = dsp::upperMedian(w) / std::sqrt(5.25);          // 8 equal-step levels (+-0.5 ... +-3.5 steps): rms = step x sqrt(5.25). An estimate.
            r.lastHeardAgoSec = std::max(0.0, now - lastEndT[h]);
            r.active = nBursts[h] >= (uint64_t)kMinBursts && r.channelsSeen >= kMinChannels && r.lastHeardAgoSec < kActiveSec;
            if (!r.active) continue;
            if (!cDone[h] || (nBursts[h] >= cAt[h] + 16 && now - cAtT[h] >= 1.0)) { scanPeriod(h); cDone[h] = true; cAt[h] = nBursts[h]; cAtT[h] = now; }
            if (cCoh[h] >= 0.6 && cPeriod[h] > 0) { r.hopRate = 1.0 / cPeriod[h]; r.coherence = cCoh[h]; }
            act.push_back(h);
        }
        for (size_t i = 0; i < act.size(); i++) {
            DtrHopsetInfo& r = o.hop[act[i]]; r.group = (int)i + 1;
            for (size_t j = 0; j < act.size(); j++) {
                if (i == j) continue;
                for (size_t a = hs[act[i]].size() > 40 ? hs[act[i]].size() - 40 : 0; a < hs[act[i]].size() && !r.overlapsOther; a++)
                    for (size_t b = hs[act[j]].size() > 40 ? hs[act[j]].size() - 40 : 0; b < hs[act[j]].size(); b++) {
                        const Burst &x = hs[act[i]][a], &y = hs[act[j]][b];
                        if (x.t0 < y.t0 + y.dur && y.t0 < x.t0 + x.dur) { r.overlapsOther = true; break; }
                    }
            }
        }
        o.hopsetsActive = (int)act.size();
        o.state = !act.empty() ? 2 : (ok ? 1 : 0);
        o.dataValid = ok > 0;
        { std::vector<double> l; for (int h : act) l.push_back(o.hop[h].levelDb); o.snrDb = (float)dsp::upperMedian(l); }
        o.map.assign(map.begin(), map.end());
        return o.seq != lastSeq;
    }
};

DtrReceiver::DtrReceiver() : p_(new Impl) {}
DtrReceiver::~DtrReceiver() = default;
void DtrReceiver::configure(double r) { p_->configure(r); if (p_->isReady && p_->log) p_->log("DTR: following the 902 - 928 MHz hop channels"); }
void DtrReceiver::setSignalOffset(double hz) { if (hz != p_->offset) { p_->offset = hz; p_->rebuild(); } }
void DtrReceiver::setDialFreqHz(double hz) { if (hz > 0 && hz != p_->dial) { p_->dial = hz; p_->rebuild(); } }
bool DtrReceiver::ready() const { return p_->isReady; }
void DtrReceiver::reset() { p_->resetState(); }
void DtrReceiver::feed(const cf32* x, size_t n) { p_->feed(x, n); }
bool DtrReceiver::telemetry(DtrTelemetry& o, uint64_t s) { return p_->telemetry(o, s); }
void DtrReceiver::clearResults() { p_->clearAll(); }
std::string DtrReceiver::saveResults() const { return std::string(); }
bool DtrReceiver::loadResults(const std::string&) { return false; }
void DtrReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->log = std::move(cb); }

ModeTuning dtrTuning() {
    ModeTuning t;
    t.stdMode = 914; t.id = "dtr"; t.name = "Motorola DTR (900 MHz FHSS)";
    t.minMhz = 902; t.maxMhz = 928; t.defMhz = 915.0;
    t.sampleRate = 20000000;
    t.basebandHz = 0;
    t.bandwidthMhz = 20;
    t.minSampleRate = 1000000;
    t.tuneOffsetHz = 0;
    return t;
}

} // namespace dect2
