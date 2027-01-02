// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bluetooth LE advertising monitor (see ble_rx.h).
#include "dect2/ble/ble_rx.h"
#include "ble_simd.h"
#include "dect2/wirecap/wire.h"
#include "dect2/automation/engine.h"
#include "dect2/results/results_io.h"
#include "dect2/ble/ble_tel.h"
#include "dect2/ble/ble_proto.h"
#include "dect2/net/feeds.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include <unordered_map>
#include <vector>
#include "dect2/common/bits.h"
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr double kOut = 4e6;              // demodulator rate: 4 samples per bit
constexpr int kSps = 4;
constexpr int kMean = 160;                // the mean the bits are sliced against: 40 bits
constexpr int kLag = 120;                 // it ends this many samples after the bit, so from the first address bit on it is the packet's own. With the samples
                                          // before the bit it is the noise before the packet, and an offset of 100 kHz loses the address
constexpr double kTrack = 1.0 / 256;      // the packet's middle follows the carrier over about this many bits (Bluetooth allows 50 kHz of drift in a packet)
constexpr int kMaxBytes = ble::kMaxPdu + 3;
constexpr int kNeed = (kMaxBytes * 8 + 2) * kSps + 8;   // samples after the access address a candidate waits for
constexpr int kHist = 40 * kSps + 16;     // samples kept before the oldest pending candidate (and at least kMean)
constexpr int kBlock = 256;               // 4 Msps samples made at a time (a multiple of 64)
constexpr int kKeep = kHist + kNeed + 2 * kBlock;   // the most samples that are still needed after a block
constexpr double kHzUnit = 2;             // the frequencies are integers in this unit: a sum of 4 x kMean of the largest, 1 MHz, has room twice in 32 bits

}

struct BleReceiver::Impl {
    std::mutex mu;
    std::function<void(const std::string&)> log;
    std::function<void(const ble::Adv&, int, float)> onPacket;
    double rateSet = 0, offsetSet = 0, centerSet = 0;
    std::atomic<bool> resetReq{true}, clearReq{false};
    std::atomic<double> centerHz{0};

    double rate = 0, offset = 0;
    int64_t nIn = 0;
    // Front end: the input is mixed and collected in whole blocks of K samples, whatever the calls bring, so the packets do not depend on them. The
    // mixer's table starts over with each block; the last samples of the block before are turned to the new block's phase, and what the filter gives
    // is turned by the block's own (one product per output, not per input sample).
    int K = kBlock, fill = 0;
    std::complex<double> lo{1, 0}, loBlock{1, 0};
    int loCount = 0;
    int L = 1, tapsN = 1;                 // the taps, and with the zeros that fill up a multiple of 8
    std::vector<float> taps, hr, hi;      // hr / hi: the last L samples of the block before, then this block
    std::vector<std::complex<float>> stepTab;
    enum class Front { Whole, Direct, Between } front = Front::Between;   // initFront
    int D = 1;                            // Whole: input samples per output
    int LB = 1;
    std::vector<float> tapsB, br, bi;     // Whole: the second filter, and its input (LB - 1 samples of the past first)
    double step = 1;
    int64_t outK = 0, nBlock = 0;         // the next output; the input sample the block starts at
    // demodulator at 4 Msps. Everything the search and the decoder read is in arrays with the past in front: index = position - base + kHist
    std::vector<float> yr, yi;            // the filtered samples
    std::vector<int32_t> sm;              // the frequency summed over a bit (4 samples), in kHzUnit
    int32_t fz[kBlock + 3] = {};          // the frequency of each sample, the last three of the block before first
    int32_t mean = 0;                     // the sum of the last kMean of sm (integers: exact, it cannot drift)
    uint64_t hard[2] = {};                // the hard bits of the last 128 samples
    int64_t base = 0, got = 0, done = 0, skipUntil = 0;   // the first position kept; samples filtered; samples searched
    struct Cand { int64_t at; int errs; };
    std::deque<Cand> cands;
    // results
    BleTelemetry tel, pub;
    std::unordered_map<std::string, size_t> devIdx;
    double power = 0; int64_t nPower = 0;
    double nextReport = 0, lastGood = -100;
    double snrAvg = 0;

    double sigSec() const { return rate > 0 ? nIn / rate : 0; }

    int hintChannel() const {
        const double c = centerHz.load();
        return c > 0 ? ble::advChannelOf((c + offset) / 1e6) : 0;
    }

    void initFront() {
        lo = 1; loCount = 0;
        step = rate / kOut;
        // windowed sinc (Hamming), unit gain at DC, reversed: the dot runs over the history oldest first
        auto design = [](std::vector<float>& h, int n, double fc) {
            h.assign((size_t)n, 0.f);
            double sum = 0;
            for (int i = 0; i < n; i++) {
                const double m = i - (n - 1) / 2.0;
                const double s = m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m);
                const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
                h[(size_t)i] = (float)(s * w);
                sum += s * w;
            }
            for (float& t : h) t = (float)(t / sum);
            std::reverse(h.begin(), h.end());
        };
        // cut-off 650 kHz over 6.5 us: the GFSK main lobe passes, the noise beyond it does not. When the rate is a whole multiple of 4 Msps (20 Msps
        // for Remote ID) in two stages (3.9): a short filter at the input rate that keeps out what would fold into the passband and the transition of
        // the second one at 4 Msps (cut-off 2 MHz over 1.5 us: flat to 0.9 MHz, stopband from 3.1 MHz), then the same 650 kHz filter at 4 Msps:
        // the same response for less than half the arithmetic. (The demodulator does better at some sampling phases than at others, so the delay is
        // kept as it was: on the generator's packets a delay off by a fraction of a 4 Msps sample cost up to a third of them at 9 dB.)
        front = rate > 0 && step >= 2 && std::fabs(step - std::round(step)) < 1e-9 ? Front::Whole : rate > 0 && step == 1 ? Front::Direct : Front::Between;
        if (front == Front::Whole) {
            // its delay a whole number of 4 Msps samples, so the instants the demodulator sees fall where they did with one stage
            D = (int)std::lround(step);
            L = 2 * D * 3 + 1;
            design(taps, L, 2.0e6 / rate);
            LB = std::max(15, (int)std::ceil(6.5 * kOut / 1e6)) | 1;
            design(tapsB, LB, 650e3 / kOut);
            br.assign((size_t)(LB + kBlock + 32), 0.f); bi = br;
            K = kBlock * D;
        } else {
            L = std::max(15, (int)std::ceil(6.5 * rate / 1e6)) | 1;
            design(taps, L, 650e3 / rate);
            K = front == Front::Direct ? kBlock : std::max(kBlock, L);   // the outputs of a block are at most as many as its samples
        }
        tapsN = (L + 7) & ~7;
        taps.resize((size_t)tapsN, 0.f);
        hr.assign((size_t)(L + K + 32), 0.f); hi = hr;
        stepTab.resize((size_t)K);
        const double w = -2 * kPi * offset / std::max(rate, 1.0);
        for (int j = 0; j < K; j++) stepTab[(size_t)j] = std::complex<float>(std::polar(1.0, w * j));
        loBlock = std::polar(1.0, w * K);
        outK = 0; nIn = 0; nBlock = 0; fill = 0;
    }

    void resetDemod() {
        base = got = done = 0; skipUntil = skipUntilPkt = 0;
        const size_t room = (size_t)(3 * kKeep + kHist + std::max(K, kBlock) + 64);
        yr.assign(room, 0.f); yi.assign(room, 0.f); sm.assign(room, 0);
        for (int32_t& f : fz) f = 0;
        mean = 0; hard[0] = hard[1] = 0;
        cands.clear();
    }

    // The device table and the packet log stay through resets: Clear and a loaded file reach the feed thread's copy through these requests (mu), and the
    // published report at once
    bool resClear = false, resLoad = false;
    BleTelemetry loaded;
    double loadedAt = 0;                   // the report's clock the loaded lists are on
    static void moveLists(BleTelemetry& to, BleTelemetry& from) {
        to.devices = std::move(from.devices); to.log = std::move(from.log);
        from.devices.clear(); from.log.clear();
    }
    static void shiftTimes(BleTelemetry& t, double dt) {
        for (auto& d : t.devices) { d.firstSec += dt; d.lastSec += dt; }
        for (auto& p : t.log) p.sec += dt;
    }
    void takeRequests() {   // feed thread
        std::lock_guard<std::mutex> lk(mu);
        if (!resClear && !resLoad) return;
        if (resClear) { BleTelemetry e; moveLists(tel, e); resClear = false; }
        if (resLoad) { shiftTimes(loaded, tel.timeSec - loadedAt); moveLists(tel, loaded); resLoad = false; }
        reindex();
    }
    void resetState() {
        { std::lock_guard<std::mutex> lk(mu); rate = rateSet; offset = offsetSet; }
        initFront();
        resetDemod();
        power = 0; nPower = 0; nextReport = 0.25 * rate; lastGood = -100;
        tel.inputRate = rate;
        shiftTimes(tel, -tel.timeSec);    // the lists stay (clearResults): the clock starts again
        tel.timeSec = 0;
    }

    void clearAll() {
        const uint64_t seq = tel.seq;
        tel = BleTelemetry(); tel.seq = seq; tel.inputRate = rate;
        devIdx.clear();
        snrAvg = 0;
    }

    // ---------------------------------------------------------------- front end

    // Up to a block's rest of the input
    void take(const cf32* x, int k) {
        float* rr = hr.data() + L + fill;
        float* ri = hi.data() + L + fill;
        ble::mix(reinterpret_cast<const float*>(x), reinterpret_cast<const float*>(stepTab.data() + fill), rr, ri, k);
        power += (double)ble::energy(rr, k) + (double)ble::energy(ri, k);   // the mixer's gain is 1
        nPower += k;
        nIn += k;
        fill += k;
        if (fill == K) { block(); fill = 0; }
    }

    // A whole block: the low-pass FIR at the instants an output sample needs (linear interpolation to 4 Msps between two of them)
    void block() {
        float* oa = yr.data() + (got - base + kHist);
        float* ob = yi.data() + (got - base + kHist);
        const float lc = (float)lo.real(), ls = (float)lo.imag();
        int no = 0;
        if (front == Front::Whole) {
            no = kBlock;
            ble::decimate(taps.data(), tapsN, hr.data() + 1, hi.data() + 1, D, br.data() + LB - 1, bi.data() + LB - 1, no);   // output k ends at input k D
            ble::rotate(br.data() + LB - 1, bi.data() + LB - 1, lc, ls, no);
            ble::firSym(tapsB.data(), LB / 2, br.data(), oa, no);
            ble::firSym(tapsB.data(), LB / 2, bi.data(), ob, no);
            std::memmove(br.data(), br.data() + no, sizeof(float) * (size_t)(LB - 1));
            std::memmove(bi.data(), bi.data() + no, sizeof(float) * (size_t)(LB - 1));
        } else if (front == Front::Direct) {
            no = kBlock;
            ble::firSym(taps.data(), L / 2, hr.data() + 1, oa, no);
            ble::firSym(taps.data(), L / 2, hi.data() + 1, ob, no);
            ble::rotate(oa, ob, lc, ls, no);
        } else {
            // sample f of the stream is at buffer index f - nBlock + L (the window of L samples ending there starts at f - nBlock + 1)
            for (const int64_t end = nBlock + K;;) {
                const double t = (double)outK * step;
                const int64_t f = (int64_t)std::floor(t);
                const float fr = (float)(t - (double)f);
                const bool interp = fr >= 1e-6f;
                if (f + (interp ? 1 : 0) >= end) break;
                float a[2], b[2];   // two windows, one sample apart
                const int64_t at = f - nBlock + 1;
                ble::decimate(taps.data(), tapsN, hr.data() + at, hi.data() + at, 1, a, b, interp ? 2 : 1);
                oa[no] = interp ? a[0] * (1 - fr) + a[1] * fr : a[0];
                ob[no] = interp ? b[0] * (1 - fr) + b[1] * fr : b[0];
                no++; outK++;
            }
            ble::rotate(oa, ob, lc, ls, no);
        }
        got += no;
        while (got - done >= 64) search((int)std::min<int64_t>((got - done) & ~(int64_t)63, kBlock));
        process();
        // the last L samples become the history of the next block, turned to its phase
        std::memmove(hr.data(), hr.data() + K, sizeof(float) * (size_t)L);
        std::memmove(hi.data(), hi.data() + K, sizeof(float) * (size_t)L);
        ble::rotate(hr.data(), hi.data(), (float)loBlock.real(), (float)-loBlock.imag(), L);
        lo *= loBlock;
        if (++loCount >= 64) { lo /= std::abs(lo); loCount = 0; }
        nBlock += K;
    }

    // ---------------------------------------------------------------- demodulator

    // cnt samples (a multiple of 64, at most kBlock) from done on: their frequency, the smoothing, the slicer against a mean around each bit, and the
    // access address in the hard bits (kLag late), 64 positions at a time
    void search(int cnt) {
        const size_t o = (size_t)(done - base + kHist);
        ble::discriminate(yr.data() + o, yi.data() + o, (float)(kOut / (2 * kPi) / kHzUnit), fz + 3, cnt);
        int32_t* s = sm.data() + o;
        ble::box(fz + 3, s, cnt);
        std::memmove(fz, fz + cnt, 3 * sizeof fz[0]);
        int32_t cmp[kBlock];                   // below 0: a one
        mean = ble::slice(s, kMean, kLag, mean, cmp, cnt);
        for (int j = 0; j < cnt; j += 64) {
            const uint64_t w = ble::signBits64(cmp + j), h1 = hard[1], h0 = hard[0];
            hard[0] = h1; hard[1] = w;
            uint64_t one = 0;
            for (uint64_t hit = ble::matchAddress(ble::kAdvAccess, w, h1, h0, one); hit; hit &= hit - 1) {
                const int b = std::countr_zero(hit);
                const int64_t at = done + j + b - kLag;
                if (at < skipUntil) continue;
                cands.push_back({at, (int)(one >> b & 1)});
                skipUntil = at + kSps;
                tel.aaHits++;
            }
        }
        done += cnt;
    }

    float at(int64_t k) const { return (float)sm[(size_t)(k - base + kHist)] * (float)(kHzUnit / kSps); }

    void process() {
        const int64_t end = done;
        while (!cands.empty() && cands.front().at + kNeed < end) {
            const Cand c = cands.front();
            cands.pop_front();
            if (c.at < skipUntilPkt) continue;
            decode(c);
        }
        // drop what no candidate needs any more
        const int64_t keepFrom = std::max<int64_t>(0, cands.empty() ? end - kLag : cands.front().at);
        if (got - base > 2 * kKeep) {
            const size_t drop = (size_t)(keepFrom - base), n = (size_t)(got - keepFrom + kHist);
            std::memmove(yr.data(), yr.data() + drop, n * sizeof(float));
            std::memmove(yi.data(), yi.data() + drop, n * sizeof(float));
            std::memmove(sm.data(), sm.data() + drop, n * sizeof(int32_t));
            base = keepFrom;
        }
    }
    int64_t skipUntilPkt = 0;

    void decode(const Cand& cd) {
        // the sample phase with the widest eye over the access address
        int64_t best = -1; double bestEye = -1e30, m1b = 0, m0b = 0;
        for (int d = -1; d < kSps; d++) {
            const int64_t c = cd.at + d;
            if (c - 31 * kSps < 0) continue;
            double m1 = 0, m0 = 0; int n1 = 0, n0 = 0;
            for (int k = 0; k < 32; k++) {
                const float v = at(c - (31 - k) * kSps);
                if (ble::kAdvAccess >> k & 1) { m1 += v; n1++; } else { m0 += v; n0++; }
            }
            m1 /= n1; m0 /= n0;
            if (m1 - m0 > bestEye) { bestEye = m1 - m0; best = c; m1b = m1; m0b = m0; }
        }
        if (best < 0 || bestEye < 2 * 60e3) return;   // no eye: noise that happened to match
        double thr = (m1b + m0b) / 2, dev = (m1b - m0b) / 2;
        // the level of a bit with its neighbours' spill (GFSK BT 0.5 and the smoothing): s = dc + c0 a(k) + c1 (a(k-1) + a(k+1)), fitted on the
        // preamble and access address, then a 4-state Viterbi over the PDU (the state: the last two bits)
        int known[40];
        for (int k = 0; k < 8; k++) known[k] = (ble::kAdvAccess & 1) ? (0x55 >> k & 1) : (0xAA >> k & 1);
        for (int k = 0; k < 32; k++) known[8 + k] = ble::kAdvAccess >> k & 1;
        double A[3][3] = {}, B[3] = {};
        for (int k = 1; k < 39; k++) {
            const int64_t pos = best - (int64_t)(39 - k) * kSps;
            if (pos < 0) continue;
            const double x[3] = {1, known[k] ? 1.0 : -1.0, (known[k - 1] ? 1.0 : -1.0) + (known[k + 1] ? 1.0 : -1.0)};
            const double v = at(pos);
            for (int r = 0; r < 3; r++) { B[r] += x[r] * v; for (int c = 0; c < 3; c++) A[r][c] += x[r] * x[c]; }
        }
        double cf[3] = {thr, dev, 0};
        {   // Gauss-Jordan on the 3 x 3 normal equations
            double M[3][4];
            for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) M[r][c] = A[r][c]; M[r][3] = B[r]; }
            bool ok = true;
            for (int c = 0; c < 3 && ok; c++) {
                int pv = c;
                for (int r = c + 1; r < 3; r++) if (std::fabs(M[r][c]) > std::fabs(M[pv][c])) pv = r;
                if (std::fabs(M[pv][c]) < 1e-9) { ok = false; break; }
                for (int k = 0; k < 4; k++) std::swap(M[c][k], M[pv][k]);
                for (int r = 0; r < 3; r++) if (r != c) { const double f = M[r][c] / M[c][c]; for (int k = 0; k < 4; k++) M[r][k] -= f * M[c][k]; }
            }
            if (ok) for (int r = 0; r < 3; r++) cf[r] = M[r][3] / M[r][r];
        }
        if (cf[1] < 30e3) return;
        thr = cf[0]; dev = cf[1];
        double var = 0; int nv = 0;
        for (int k = 1; k < 39; k++) {
            const int64_t pos = best - (int64_t)(39 - k) * kSps;
            if (pos < 0) continue;
            const double m = cf[0] + cf[1] * (known[k] ? 1 : -1) + cf[2] * ((known[k - 1] ? 1 : -1) + (known[k + 1] ? 1 : -1));
            var += (at(pos) - m) * (at(pos) - m); nv++;
        }
        var /= std::max(1, nv);
        constexpr int N = kMaxBytes * 8;
        static thread_local std::vector<uint8_t> dec;
        dec.assign((size_t)(N + 1) * 4, 0);
        double met[4], nm[4];
        double drift[4] = {}, ne[4] = {};               // how far the carrier has moved since the access address, along each state's path
        for (double& m : met) m = 1e300;
        met[known[38] << 1 | known[39]] = 0;            // state (a(j-1), a(j)) at j = -1: the access address' last two bits
        double lev[8];                                  // the model's level for (a(j-1), a(j), a(j+1))
        for (int q = 0; q < 8; q++) lev[q] = cf[0] + cf[1] * ((q >> 1 & 1) ? 1 : -1) + cf[2] * (((q >> 2) & 1 ? 1 : -1) + ((q & 1) ? 1 : -1));
        int run = -1;                                     // the next step
        auto extend = [&](int to) {
            for (int& j = run; j < to - 1; j++) {
                const double v = at(best + (int64_t)(j + 1) * kSps);
                for (double& m : nm) m = 1e300;
                uint8_t* d = &dec[(size_t)(j + 1) * 4];
                for (int st = 0; st < 4; st++) {
                    if (met[st] >= 1e299) continue;
                    const double u = v - drift[st];
                    for (int b = 0; b < 2; b++) {
                        const double e = u - lev[st << 1 | b];
                        const double m = met[st] + e * e;
                        const int ns = (st << 1 | b) & 3;
                        if (m < nm[ns]) { nm[ns] = m; d[ns] = (uint8_t)st; ne[ns] = e; }
                    }
                }
                double nd[4];
                for (int k = 0; k < 4; k++) nd[k] = drift[d[k]] + kTrack * std::clamp(ne[k], -dev, dev);
                for (int k = 0; k < 4; k++) { met[k] = nm[k]; drift[k] = nd[k]; }
            }
        };
        // The first bytes of the PDU from the best path over the steps run so far
        uint8_t raw[kMaxBytes];
        auto trace = [&](int bytes) {
            int st = 0;
            for (int k = 1; k < 4; k++) if (met[k] < met[st]) st = k;
            std::memset(raw, 0, sizeof raw);
            for (int j = run; j >= 0; j--) {                  // the state after step j - 1 holds a(j) in its low bit
                if (j < 8 * bytes) raw[j >> 3] |= (uint8_t)((st & 1) << (j & 7));
                st = dec[(size_t)j * 4 + (size_t)st];
            }
        };
        const int hint = hintChannel();
        uint8_t head[2] = {};
        int order[3] = {37, 38, 39};
        if (hint) { order[0] = hint; int k = 1; for (int c = 37; c <= 39; c++) if (c != hint) order[k++] = c; }
        // Only as far as the packet goes: the header, then for each channel's whitening the length it gives (the tuned channel first, then the shortest),
        // each with some bits after it for the paths to merge. If none passes the CRC, once more over the longest a packet can be.
        constexpr int kTail = 24;
        extend(16 + kTail); trace(2); std::memcpy(head, raw, 2);
        auto lengthOn = [&](int ch) { uint8_t h[2] = {head[0], head[1]}; ble::whiten(h, 2, ch); return (int)h[1]; };
        std::sort(order + (hint ? 1 : 0), order + 3, [&](int x, int y) { const int lx = lengthOn(x), ly = lengthOn(y); return lx != ly ? lx < ly : x < y; });
        for (int att = 0; att < 6; att++) {
            const int ch = order[att % 3];
            if (att == 3 && run >= N - 1) break;
            if (att < 3) {
                extend(std::min(N, (2 + lengthOn(ch) + 3) * 8 + kTail));
                trace(kMaxBytes);
            } else if (att == 3) { extend(N); trace(kMaxBytes); }
            uint8_t pdu[kMaxBytes];
            memcpy(pdu, raw, 2);
            ble::whiten(pdu, 2, ch);
            const int len = pdu[1];
            const int total = 2 + len + 3;
            memcpy(pdu, raw, (size_t)total);
            ble::whiten(pdu, (size_t)total, ch);
            const uint32_t crc = ble::crc24(pdu, (size_t)(2 + len));
            const uint32_t got = (uint32_t)pdu[2 + len] | (uint32_t)pdu[3 + len] << 8 | (uint32_t)pdu[4 + len] << 16;
            if (crc != got) continue;
            ble::Adv a;
            if (!ble::parsePdu(pdu, (size_t)(2 + len), a)) continue;
            // the packet is good
            const int64_t pEnd = best + (int64_t)total * 8 * kSps;
            skipUntilPkt = pEnd;
            skipUntil = std::max(skipUntil, pEnd);
            const int64_t pBeg = std::max<int64_t>(0, best - 32 * kSps);
            const int np = (int)(pEnd - pBeg);
            const double pw = (double)ble::energy(yr.data() + (pBeg - base + kHist), np) + (double)ble::energy(yi.data() + (pBeg - base + kHist), np);
            const float rssi = (float)(10 * std::log10(pw / std::max(1, np) + 1e-20));
            const double snr = var > 0 ? 10 * std::log10(dev * dev / var) : 40;
            snrAvg = tel.blocksOk == 0 ? snr : 0.8 * snrAvg + 0.2 * snr;
            tel.cfoHz = thr;
            tel.deviationHz = (float)dev;
            if (wire::on(wire::Ble)) wire::Hub::get().publish(wire::Ble, wire::bleLl(pdu, (size_t)total));   // de-whitened PDU and CRC
            accept(a, ch, rssi, (double)best / kOut);
            return;
        }
        if (cd.errs == 0) tel.blocksBad++;
    }

    void accept(const ble::Adv& a, int ch, float rssi, double sec) {
        tel.blocksOk++;
        if (onPacket) onPacket(a, ch, rssi);
        if (a.type >= 0 && a.type < 8) tel.perType[a.type]++;
        tel.perChannel[ch - 37]++;
        tel.lastChannel = ch;
        lastGood = sigSec();
        const int64_t wall = (int64_t)time(nullptr);
        // the log
        BlePacket p;
        p.wallTime = wall; p.sec = sec; p.channel = ch; p.type = a.type; p.rssi = rssi; p.len = a.len; p.info = a.summary;
        const bool sentByPeer = a.type == ble::ScanReq || a.type == ble::ConnectInd;
        if (sentByPeer) { p.addr = ble::addrText(a.peer); p.random = a.txRandom; }
        else if (a.hasAdv) { p.addr = ble::addrText(a.adv); p.random = a.txRandom; }
        if (Feeds::get().wantBle()) Feeds::get().ble(p.addr, a.name, rssi);
        if (automation::wants(automation::FBle) && !p.addr.empty()) {   // the automations (automation/engine.h)
            automation::Event ev("ble.device");
            ev.at(automation::wallNow(), "BLE", 0);
            ev.str("mac", p.addr).str("name", a.name).num("rssi_db", rssi);
            automation::emit(std::move(ev));
        }
        tel.log.insert(tel.log.begin(), std::move(p));
        if (tel.log.size() > kBleLogMax) tel.log.pop_back();
        // the device that sent it
        if (sentByPeer) {
            BleDevice& d = device(a.peer, a.txRandom);
            seen(d, a, ch, rssi, wall);
            if (a.type == ble::ScanReq) { BleDevice& t = device(a.adv, a.rxRandom); t.scanned = true; }
        } else if (a.hasAdv) {
            BleDevice& d = device(a.adv, a.txRandom);
            seen(d, a, ch, rssi, wall);
            if (!a.name.empty() && (a.nameComplete || d.name.empty() || d.name.size() <= a.name.size())) d.name = a.name;
            if (!a.vendor.empty()) d.vendor = a.vendor;
            // a packet with only undecoded bytes does not replace the decoded beacon the device already has
            if (!a.beacon.empty() && (a.beaconDecoded || !d.beaconDecoded)) { d.beacon = a.beacon; d.beaconDecoded = a.beaconDecoded; }
            if (a.company >= 0) {
                d.company = a.company;
                std::string h; char b[4];
                for (size_t i = 0; i < a.mfr.size() && i < 32; i++) { snprintf(b, sizeof b, "%02X", a.mfr[i]); h += b; }
                d.mfrHex = h;
            }
            if (!a.services.empty()) {
                std::string s;
                for (const auto& x : a.services) { if (!s.empty()) s += ", "; s += x; }
                d.services = s;
            }
            if (a.txPower != 127) d.txPower = a.txPower;
            if (a.flags >= 0) d.flags = a.flags;
            if (a.type == ble::AdvInd || a.type == ble::AdvDirectInd || (a.type == ble::AdvExtInd && (a.advMode & 1))) d.connectable = true;
            if (a.type == ble::AdvInd || a.type == ble::AdvScanInd || (a.type == ble::AdvExtInd && (a.advMode & 2))) d.scannable = true;
            if (a.type == ble::AdvExtInd) d.extended = true;
        }
    }

    BleDevice& device(const uint8_t addr[6], bool random) {
        const std::string key = ble::addrText(addr) + (random ? "r" : "p");
        auto it = devIdx.find(key);
        if (it != devIdx.end()) return tel.devices[it->second];
        if (tel.devices.size() >= kBleDevMax) {   // forget the longest unheard
            size_t old = 0;
            for (size_t i = 1; i < tel.devices.size(); i++) if (tel.devices[i].lastSec < tel.devices[old].lastSec) old = i;
            tel.devices.erase(tel.devices.begin() + (ptrdiff_t)old);
            reindex();
        }
        BleDevice d;
        d.addr = ble::addrText(addr);
        d.random = random;
        d.kind = ble::addrKind(random, addr);
        d.firstSec = sigSec();
        d.firstWall = (int64_t)time(nullptr);
        tel.devices.push_back(std::move(d));
        devIdx[key] = tel.devices.size() - 1;
        if (log && tel.devices.size() <= 20) log("BLE: new device " + ble::addrText(addr) + " (" + ble::addrKindName(ble::addrKind(random, addr)) + ")");
        return tel.devices.back();
    }

    void reindex() {
        devIdx.clear();
        for (size_t i = 0; i < tel.devices.size(); i++) devIdx[tel.devices[i].addr + (tel.devices[i].random ? "r" : "p")] = i;
    }

    void seen(BleDevice& d, const ble::Adv& a, int ch, float rssi, int64_t wall) {
        d.packets++;
        d.rssi = rssi;
        d.rssiHist.push_back(rssi);
        if (d.rssiHist.size() > kBleRssiHist) d.rssiHist.erase(d.rssiHist.begin());
        d.lastSec = sigSec();
        d.lastWall = wall;
        if (a.type >= 0 && a.type < 32) d.pduMask |= 1u << a.type;
        d.chanMask |= (uint8_t)(1 << (ch - 37));
    }

    void report() {
        tel.seq++;
        tel.timeSec = sigSec();
        tel.levelDb = nPower ? (float)(10 * std::log10(power / (double)nPower + 1e-20)) : -200.f;
        power = 0; nPower = 0;
        tel.channel = hintChannel();
        tel.snrDb = (float)snrAvg;
        tel.state = sigSec() - lastGood < 5 ? 1 : 0;
        tel.dataValid = tel.state >= 1;
        BleTelemetry out = tel;
        std::stable_sort(out.devices.begin(), out.devices.end(), [](const BleDevice& x, const BleDevice& y) { return x.lastSec > y.lastSec; });
        std::lock_guard<std::mutex> lk(mu);
        pub = std::move(out);
    }
};

BleReceiver::BleReceiver() : p_(std::make_unique<Impl>()) {}
BleReceiver::~BleReceiver() = default;

void BleReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void BleReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
void BleReceiver::setCenterHz(double hz) { p_->centerHz = hz; }
bool BleReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= bleTuning().minSampleRate - 1; }
void BleReceiver::reset() { p_->resetReq = true; }
void BleReceiver::clearDevices() {
    {
        std::lock_guard<std::mutex> lk(p_->mu);   // the report at once; the feed thread's lists (and counters) on its next block
        BleTelemetry e;
        Impl::moveLists(p_->pub, e);
        p_->resLoad = false;
        p_->pub.seq++;
    }
    p_->clearReq = true;
}
void BleReceiver::clearResults() { clearDevices(); }

void BleReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    if (m.clearReq.exchange(false)) m.clearAll();
    m.takeRequests();
    if (m.rate < bleTuning().minSampleRate - 1 || n == 0) {
        if (m.rate > 0) { m.nIn += (int64_t)n; if ((double)m.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); } }
        return;
    }
    for (size_t i = 0; i < n;) {
        // in blocks, cut at the reports
        const int64_t toReport = std::max<int64_t>(1, (int64_t)std::ceil(m.nextReport) - m.nIn);
        const int k = (int)std::min<int64_t>({(int64_t)(n - i), (int64_t)(m.K - m.fill), toReport});
        m.take(x + i, k);
        i += (size_t)k;
        if ((double)m.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); }
    }
}

std::string BleReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return results::pack(p_->pub.timeSec, p_->pub.devices, p_->pub.log);
}
bool BleReceiver::loadResults(const std::string& blob) {
    double t0 = 0;
    BleTelemetry l;
    if (!results::unpack(blob, t0, l.devices, l.log)) return false;
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl::shiftTimes(l, p_->pub.timeSec - t0);
    BleTelemetry c = l;
    Impl::moveLists(p_->pub, c);
    Impl::moveLists(p_->loaded, l);
    p_->loadedAt = p_->pub.timeSec;
    p_->resLoad = true;
    p_->pub.seq++;
    return true;
}
bool BleReceiver::telemetry(BleTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
void BleReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }
void BleReceiver::setPacketCallback(std::function<void(const ble::Adv&, int, float)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->onPacket = std::move(cb); }

ModeTuning bleTuning() {
    ModeTuning t;
    t.stdMode = 53; t.id = "ble"; t.name = "Bluetooth LE";
    t.minMhz = 2400; t.maxMhz = 2484; t.defMhz = 2402;   // advertising channel 37
    t.sampleRate = 4000000;                  // one advertising channel at a time (all three span 78 MHz)
    t.basebandHz = 0;
    t.bandwidthMhz = 2;
    t.minSampleRate = 4000000;
    t.tuneOffsetHz = 1000000;                // the radio sits 1 MHz above the channel, away from its DC spike
    return t;
}

} // namespace dect2
