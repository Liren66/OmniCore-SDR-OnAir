// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// nRF24L01 Enhanced ShockBurst sniffer, see nrf24_rx.h
#include "dect2/nrf24/nrf24_rx.h"
#include "dect2/nrf24/nrf24_proto.h"
#include "dect2/nrf24/nrf24_tel.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/timecompat.h"
#include "../dsp/gfsk_block_front.h"
#include "../rclink/burst_vec.h"
#include "../wifi/wifi_simd.h"
#include "nrf24_vec.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <vector>

namespace dect2 {

namespace {

// boxSym: the length of the average over the discriminator output before the slicer, in symbols (measured: 0.5 for 250 kbit/s, 1 for the faster rates)
struct RateDef { int kbps; double bps, devHz, cutoffHz, boxSym; };
const RateDef kRates[3] = {{250, 250e3, 160e3, 450e3, 0.5}, {1000, 1e6, 160e3, 900e3, 1.0}, {2000, 2e6, 320e3, 1500e3, 1.0}};
constexpr double kPreRollSec = 70e-6;   // before the detection point: the detector is up to about a time constant late
constexpr double kMaxBurstSec = 2e-3;   // the longest frame takes 1.3 ms at 250 kbit/s, and no candidate is taken from a burst of more than 1.65 ms
constexpr double kDetCutoffHz = 450e3;   // the burst detector looks at the signal through the narrowest of the filters

// the low-pass of every filter here: a triangle, two averages of L samples one after the other
std::vector<double> triangle(int L) {
    std::vector<double> h((size_t)(2 * L - 1));
    for (int i = 0; i < 2 * L - 1; i++) h[(size_t)i] = (double)(L - std::abs(i - (L - 1))) / ((double)L * L);
    return h;
}

// The burst detector: the signal's power behind the filter about two million times a second, averaged over a few independent samples of the filtered
// noise (or noise alone would trigger), against a noise floor that follows the quiet times.
struct Det {
    int hop = 1, taps = 1;                 // input samples per power value; filter length, with the zeros in front that fill the last vector
    std::vector<float> cr, ci;             // the filter moved to the channel, every tap twice
    float pe = 0, nf = 0, aPe = 0.1f, aDown = 0.01f, aUp = 1e-6f;
    bool init = false;
    bool known = false;                    // the floor was learnt over more samples in a row than a frame has: lost samples (zeros) do not change it
    int64_t count = 0, warm = 0, quiet = 0, quietEnough = 0;
    double tau = 13e-6;
    void setup(double fs, double cutoffHz, double offsetHz) {
        const std::vector<double> h = triangle(std::max(1, (int)std::lround(0.32 * fs / cutoffHz)));
        hop = std::max(1, (int)(fs / 2e6));
        taps = ((int)h.size() + 3) / 4 * 4;
        cr.assign((size_t)(2 * taps), 0.f); ci = cr;
        const int pad = taps - (int)h.size();
        for (int i = 0; i < (int)h.size(); i++) {
            const double a = -2 * math::kPi * offsetHz / fs * i;
            for (int k = 0; k < 2; k++) { cr[(size_t)(2 * (pad + i) + k)] = (float)(h[(size_t)i] * std::cos(a)); ci[(size_t)(2 * (pad + i) + k)] = (float)(h[(size_t)i] * std::sin(a)); }
        }
        tau = 6.0 / cutoffHz;
        const double r = fs / hop;
        aPe = (float)(1 - std::exp(-1.0 / (tau * r)));
        aDown = (float)(1 - std::exp(-1.0 / (20e-6 * r)));
        aUp = (float)(1 - std::exp(-1.0 / (50e-3 * r)));
        pe = nf = 0; init = known = false; count = quiet = 0; warm = (int64_t)(300e-6 * r); quietEnough = (int64_t)(kMaxBurstSec * r);
    }
    void follow(float p) {
        pe += (p - pe) * aPe;
        nf += (pe - nf) * (pe < nf ? aDown : aUp);
    }
    float limit(float ratio) const { return ratio * (nf + 1e-12f); }
};

struct Path {
    int idx = 0;
    int D = 1;
    double r2 = 0, sps = 8;
    std::vector<float> h;      // the low-pass, for firAt
    std::vector<float> half;   // from its middle tap outwards, for symFir
};

} // namespace

struct Nrf24Receiver::Impl {
    std::mutex mu, telMu;
    std::function<void(const std::string&)> log;
    double fs = 0, offsetHz = 0;
    bool running = false;
    Path path[3];
    uint64_t nIn = 0, nextReport = 0;
    // the burst detector: the signal through a 450 kHz filter (a wider one, 1.5 MHz, was tried for short 2 Mbit/s frames and made the decoding worse)
    Det det;
    float peak = 0;
    bool inB = false;
    int64_t bFrom = 0, lastAbove = 0;      // the input sample at which the detector fired; samples from there to the last one well inside the burst
    int below = 0, hold = 1;
    double tau = 13e-6;
    float snr = 0;
    // the raw samples: the pre-roll, and a whole burst while there is one. The demodulators run on them when the burst has ended.
    static constexpr int kChunk = 1024;
    std::vector<cf32> hist;
    int64_t histFrom = 0, bufFrom = 0;     // the input samples hist[0] and the burst's first
    int histLen = 0, preRoll = 0, preRaw = 0;
    int64_t nextPower = 0;                 // the input sample of the next power value
    std::vector<float> pw;                 // the power values of a chunk
    std::vector<float> tc, ts;             // the mixer's phase over a chunk
    std::vector<float> mr, mi;             // the burst moved to the channel, behind `lead` zeros
    int lead = 0;
    std::vector<int32_t> idx;
    std::vector<float> yr, yi, dBuf, pBuf; // filter output, discriminator output and power of one path
    // an episode is one burst
    bool epActive = false, epGot = false, epStrong = false;
    uint64_t epStart = 0;
    std::vector<std::pair<nrf24::Candidate, int>> epWeak;   // CRC-8 candidates: used only when no CRC-16 frame explains the burst
    float burstSnr = 0;
    std::deque<std::pair<std::string, uint64_t>> recentKeys;   // frames already taken from another path (key, input sample)
    double powAcc = 0; uint64_t powN = 0;
    float snrEma = 0;
    // results
    std::deque<Nrf24Frame> frames;
    std::deque<Nrf24Device> devices;
    std::deque<Nrf24Burst> bursts;
    uint64_t ok = 0, bad = 0, nBursts = 0, n16 = 0, n8 = 0, nr[3] = {0, 0, 0};
    double lastFrameSec = -1e9, lastBurstSec = -1e9, lastCfo = 0;
    std::map<std::string, int> knownAddr;   // addresses found, with their CRC size (a chip keeps one)
    std::map<std::string, int> pending;
    uint64_t seq = 0;
    Nrf24Telemetry pub;

    void say(const std::string& s) { if (log) log(s); }
    double nowSec() const { return fs > 0 ? (double)nIn / fs : 0; }

    void rebuild() {
        running = fs >= nrf24Tuning().minSampleRate - 1;
        if (!running) { if (fs > 0) say("nRF24: the sample rate is too low (4 Msps at least)"); return; }
        lead = 0;
        for (int i = 0; i < 3; i++) {
            Path& p = path[i];
            p.idx = i;
            p.D = std::max(1, (int)(fs / (kRates[i].bps * 12)));
            p.r2 = fs / p.D;
            p.sps = p.r2 / kRates[i].bps;
            const std::vector<double> t = triangle(std::max(1, (int)std::lround(0.32 * fs / kRates[i].cutoffHz)));
            p.h.assign(t.begin(), t.end());
            p.half.assign(p.h.begin() + (ptrdiff_t)(p.h.size() / 2), p.h.end());
            lead = std::max(lead, (int)p.h.size());
        }
        det.setup(fs, kDetCutoffHz, offsetHz);
        tau = det.tau;
        hold = std::max(1, (int)(8e-6 * fs / det.hop));
        inB = false; below = 0; snr = 0;
        preRoll = (int)std::ceil(kPreRollSec * fs) + 16;
        const int keep = preRoll + (int)(kMaxBurstSec * fs) + det.taps + 2 * det.hop;
        hist.assign((size_t)(keep + 8 * kChunk), cf32(0, 0));
        histLen = det.taps; histFrom = -histLen; nextPower = 0;   // silence before the first sample
        pw.assign((size_t)kChunk, 0.f);
        tc.resize((size_t)kChunk); ts.resize((size_t)kChunk);
        for (int i = 0; i < kChunk; i++) { const double a = std::fmod(-2 * math::kPi * offsetHz / fs * i, 2 * math::kPi); tc[(size_t)i] = (float)std::cos(a); ts[(size_t)i] = (float)std::sin(a); }
        epActive = false; recentKeys.clear(); epWeak.clear();
        nIn = 0; nextReport = 0;
        say("nRF24: listening for Enhanced ShockBurst frames (GFSK 250 kbit/s, 1 and 2 Mbit/s tried together, CRC-8 and CRC-16, addresses of 3 to 5 bytes)");
    }

    // the stored burst moved to the channel, n samples
    void mixBurst(int n) {
        const cf32* x = hist.data() + (bufFrom - histFrom);
        mr.assign((size_t)(lead + n + 16), 0.f); mi.assign((size_t)(lead + n + 16), 0.f);
        for (int at = 0; at < n; at += kChunk) {
            const double a = std::fmod(-2 * math::kPi * offsetHz / fs * at, 2 * math::kPi);
            gfskvec::mix(reinterpret_cast<const float*>(x + at), tc.data(), ts.data(), (float)std::cos(a), (float)std::sin(a), mr.data() + lead + at, mi.data() + lead + at, std::min(kChunk, n - at));
        }
    }

    // one path's discriminator output (rad per sample) and power for the stored burst of n samples (filter, decimate, FM discriminator); returns their number
    int demod(const Path& p, int n) {
        const int m = n / p.D, nT = (int)p.h.size();
        for (auto* v : {&yr, &yi, &dBuf, &pBuf}) if (v->size() < (size_t)(m + 16)) v->resize((size_t)(m + 16));
        const int from = lead + p.D - nT;   // where the filter for the first output begins
        if (p.D == 1) {
            nrf24vec::symFir(mr.data() + from, p.half.data(), nT / 2, yr.data(), m);
            nrf24vec::symFir(mi.data() + from, p.half.data(), nT / 2, yi.data(), m);
        } else {
            if (idx.size() < (size_t)m) idx.resize((size_t)m);
            for (int j = 0; j < m; j++) idx[(size_t)j] = from + j * p.D;
            gfskvec::firAt(mr.data(), mi.data(), p.h.data(), nT, idx.data(), yr.data(), yi.data(), m);
        }
        dBuf[0] = 0;
        if (m > 1) rclink::burstvec::steps(yr.data(), yi.data(), dBuf.data() + 1, m - 1);
        for (int j = 0; j < m; j++) pBuf[(size_t)j] = yr[(size_t)j] * yr[(size_t)j] + yi[(size_t)j] * yi[(size_t)j];
        return m;
    }

    // out[i] = the mean of the last b values of x up to number i (of all there are, at the beginning), times `gain`: sums of 1, 2, 4, ... values
    std::vector<float> sumA, sumB, sumC;   // scratch, kept between bursts
    void average(const float* x, int n, int b, float gain, std::vector<float>& out) {
        for (auto* v : {&sumA, &sumB, &sumC, &out}) if (v->size() < (size_t)n) v->resize((size_t)n);
        std::fill(out.begin(), out.begin() + n, 0.f);
        const float* s = x;
        float *t = sumA.data(), *u = sumB.data();
        int done = 0;
        for (int w = 1; w <= b; w *= 2) {
            if (b & w) { nrf24vec::addLagged(out.data(), s, done, sumC.data(), n); if (!done) for (int i = 0; i < n; i++) sumC[(size_t)i] = s[i]; std::swap(sumC, out); done += w; }
            if (2 * w <= b) { nrf24vec::addLagged(s, s, w, t, n); s = t; std::swap(t, u); }
        }
        const float g = gain / (float)b;
        for (int i = 0; i < n; i++) out[(size_t)i] *= g;
        for (int i = 0; i < std::min(n, b - 1); i++) out[(size_t)i] *= (float)b / (float)(i + 1);
    }

    // the bits of one path's burst: levels from the burst itself, then a clock loop on the transitions. pre = where the detector fired, activeEnd = where the signal ended
    std::vector<float> smBuf, selBuf, lvBuf;   // scratch, kept between bursts
    bool slice(const Path& p, int n, int pre, int activeEnd, std::vector<uint8_t>& bits, double& midOut) {
        if (n < 32) return false;
        const int b = std::max(1, (int)std::lround(p.sps * kRates[p.idx].boxSym));
        average(dBuf.data(), n, b, (float)(p.r2 / (2 * math::kPi)), smBuf);
        const std::vector<float>& sm = smBuf;
        pre = std::min(pre, n);
        const int a0 = std::min(n, pre + b), a1 = std::max(a0 + 1, std::min(n, activeEnd));
        if (a1 <= a0 + 16) return false;
        // the two levels: the values that 4 and 96 % of the burst are under. The average is smooth, four values a symbol tell them.
        std::vector<float>& s = selBuf;
        s.clear();
        for (int i = a0, step = std::max(1, (int)(p.sps / 4)); i < a1; i += step) s.push_back(sm[(size_t)i]);
        const ptrdiff_t iLo = (ptrdiff_t)(0.04 * (double)(s.size() - 1)), iHi = (ptrdiff_t)(0.96 * (double)(s.size() - 1));
        std::nth_element(s.begin(), s.begin() + iHi, s.end());
        const float hi = s[(size_t)iHi];
        std::nth_element(s.begin(), s.begin() + iLo, s.begin() + iHi);
        const float lo = s[(size_t)iLo];
        if (hi - lo < 0.6 * (float)kRates[p.idx].devHz) return false;   // no two-level FSK of this size here
        const float mid = 0.5f * (hi + lo);
        midOut = mid;
        // where the signal really starts: the first place after the detector's pre-roll where the power (averaged over a few microseconds) is over half of
        // the burst's own level. The slicer starts there, so that noise before the burst does not move its clock.
        int start = 0;
        {
            const int pb = std::max(1, (int)std::lround(std::max(p.sps * 0.5, 3e-6 * p.r2)));
            const int m0 = a0 + (a1 - a0) / 4, m1 = a1 - (a1 - a0) / 4;
            const float mean = gfskvec::energy(yr.data() + m0, yi.data() + m0, m1 - m0) / (float)std::max(1, m1 - m0);
            const int lim = std::min(pre + (int)std::ceil(tau * p.r2), n);
            average(pBuf.data(), lim, pb, 1.f, lvBuf);
            int first = 0;
            while (first < lim && !(lvBuf[(size_t)first] > mean / 2)) first++;
            if (first == lim) first = 0;
            start = first > pb / 2 ? first - pb / 2 : 0;
        }
        // from one change of the level to the next: the clock moves by one part of a symbol a sample, and a bit is taken every time it passes the middle
        bits.clear();
        const float inv = (float)(1.0 / p.sps);
        float ph = 0;
        bool locked = false, lev = sm[(size_t)start] > mid;
        int at = start;
        const auto advance = [&](int to) {
            const float t = ph + (float)(to - at) * inv;
            const int k = (int)(t + 0.5f);
            if (k > 0) bits.insert(bits.end(), (size_t)k, lev ? 1 : 0);
            ph = t - (float)k;
            at = to;
        };
        for (int i = start; i < a1; i += 8) {
            float v[8] = {};
            const int m = std::min(8, a1 - i);
            for (int k = 0; k < m; k++) v[k] = mid - sm[(size_t)(i + k)];
            const unsigned w = wifi::signBits8(v);
            unsigned x = (w ^ (w << 1 | (unsigned)lev)) & ((1u << m) - 1);
            for (; x; x &= x - 1) {
                const int t = i + __builtin_ctz(x);
                if (locked) { advance(t); ph *= 0.65f; }
                else { locked = true; ph = 0; at = t + 1; }   // the first transition is a bit edge
                lev = !lev;
            }
        }
        if (locked) advance(a1);
        return bits.size() >= 40;
    }

    void addFrame(const nrf24::Candidate& c, int rateIdx) {
        const nrf24::Frame& f = c.frame;
        const std::string addr = nrf24::hex(f.address);
        const std::string content = addr + "/" + std::to_string(f.pid) + "/" + std::to_string(f.noAck) + "/" + nrf24::hex(f.payload);
        bool confirmed = true;
        if (c.weak) {
            // CRC-8 is 1 in 256 by chance per candidate: accept only an address already known, or the same content a third time
            const auto k = knownAddr.find(addr);
            if (k != knownAddr.end() && k->second == 16) return;   // this address sends CRC-16 frames: a CRC-8 match is a damaged frame that passed by chance
            if (k == knownAddr.end()) {
                if (pending.size() > 256) pending.clear();
                if (++pending[content] < 3) return;   // the third sight of the same frame
                pending.erase(content);
            }
        }
        if (knownAddr.size() > 500) knownAddr.clear();
        knownAddr[addr] = f.crcBits;
        ok++;
        (f.crcBits == 16 ? n16 : n8)++;
        nr[rateIdx]++;
        lastFrameSec = nowSec();
        const int64_t utc = unixNow();
        if (!frames.empty() && frames.front().address == addr && frames.front().payloadHex == nrf24::hex(f.payload) && frames.front().pid == f.pid && frames.front().noAck == f.noAck && nowSec() - frames.front().timeSec < 2.0) {
            frames.front().repeats++;
            frames.front().timeSec = nowSec();
        } else {
            Nrf24Frame e;
            e.utc = utc; e.timeSec = nowSec(); e.rateKbps = kRates[rateIdx].kbps; e.address = addr; e.addrLen = (int)f.address.size(); e.payloadLen = (int)f.payload.size();
            e.pid = f.pid; e.noAck = f.noAck; e.crcBits = f.crcBits; e.payloadHex = nrf24::hex(f.payload); e.text = nrf24::printable(f.payload); e.snrDb = burstSnr; e.confirmed = confirmed;
            frames.push_front(e);
            if (frames.size() > kNrf24FramesMax) frames.pop_back();
        }
        Nrf24Device* dv = nullptr;
        for (auto& x : devices) if (x.address == addr) { dv = &x; break; }
        if (!dv) {
            devices.push_front(Nrf24Device());
            dv = &devices.front();
            dv->address = addr; dv->addrLen = (int)f.address.size(); dv->firstSeen = utc;
            if (devices.size() > kNrf24DevicesMax) devices.pop_back();
            say("nRF24: new address " + addr + " (" + std::to_string(kRates[rateIdx].kbps) + " kbit/s, CRC-" + std::to_string(f.crcBits) + ")");
        }
        dv->count++; dv->lastSeen = utc; dv->rateKbps = kRates[rateIdx].kbps; dv->crcBits = f.crcBits; dv->lastPayloadLen = (int)f.payload.size();
    }


    // a frame is taken once even when more than one path found it (a signal two filters both see)
    bool takeFrame(const nrf24::Candidate& c, int rateIdx) {
        const std::string key = nrf24::hex(c.frame.address) + "/" + nrf24::hex(c.frame.payload) + "/" + std::to_string(c.frame.pid) + "/" + std::to_string(c.frame.noAck);
        for (const auto& r : recentKeys) if (r.first == key && nIn - r.second < (uint64_t)(2e-3 * fs)) return false;
        recentKeys.push_back({key, nIn});
        if (recentKeys.size() > 16) recentKeys.pop_front();
        const uint64_t before = ok;
        addFrame(c, rateIdx);
        if (ok != before) { epGot = true; return true; }
        return false;
    }

    // could a frame at this rate take so long? (the rule for the candidates in endBurst, for the shortest and the longest frame there is)
    double lengthTol(double expect) const { return 0.2 * expect + 3 * tau + 6e-6; }
    bool rateFits(int i, double dur) const {
        const double lo = (8 + 8 * nrf24::kMinAddr + 9 + 8) / kRates[i].bps, hi = (8 + 8 * nrf24::kMaxAddr + 9 + 8 * nrf24::kMaxPayload + 16) / kRates[i].bps;
        return dur >= lo - lengthTol(lo) && dur <= hi + lengthTol(hi);
    }

    // the burst has ended: the demodulators run on the stored samples, then the sniffer on the bits of each
    std::vector<uint8_t> bitBuf;
    void endBurst() {
        inB = false;
        const double dur = (double)lastAbove / fs;
        if (dur >= 20e-6) {
            const int nRaw = (int)((int64_t)nIn - bufFrom);
            bool mixed = false;
            static const int order[3] = {1, 2, 0};   // 1 and 2 Mbit/s are the common ones
            for (int oi = 0; oi < 3; oi++) {
                const int pi = order[oi];
                const Path& p = path[pi];
                if (!rateFits(pi, dur)) continue;
                if (!mixed) { mixBurst(nRaw); mixed = true; }
                const int n = demod(p, nRaw);
                const int pre = preRaw / p.D, activeEnd = (int)((preRaw + lastAbove) / p.D) + 1;   // the averages lag: the last bits are decided a little after the signal ends
                std::vector<uint8_t>& bits = bitBuf;
                double mid = 0;
                std::vector<nrf24::Candidate> cand;
                if (slice(p, n, pre, activeEnd, bits, mid))
                    for (int pol = 0; pol < 2; pol++) {   // the radio may give the spectrum mirrored: then the bits are inverted
                        if (pol) for (uint8_t& v : bits) v ^= 1;
                        std::vector<nrf24::Candidate> c = nrf24::sniff(bits);
                        for (const auto& x : c) if (!x.weak) lastCfo = mid;
                        cand.insert(cand.end(), c.begin(), c.end());
                    }
                burstSnr = snr;
                for (auto& c : cand) {
                    // the burst must be as long as the frame the candidate claims, at this path's data rate (a frame read at the wrong rate, or a chance match, is not)
                    const double bitsTotal = 8 + 8 * (double)c.frame.address.size() + 9 + 8 * (double)c.frame.payload.size() + c.frame.crcBits;
                    const double expect = bitsTotal / kRates[pi].bps, tol = lengthTol(expect);
                    if (std::fabs(dur - expect) > tol) continue;
                    if (c.weak) { epWeak.push_back({c, pi}); continue; }
                    takeFrame(c, pi);
                    epStrong = true;
                }
                if (epStrong) break;   // a CRC-16 frame explains the burst: the other rates are not tried
            }
        }
        if (epActive) {
            epActive = false;
            if (!epStrong) for (auto& w : epWeak) takeFrame(w.first, w.second);   // CRC-8 candidates count only when no CRC-16 frame explains the burst
            epWeak.clear();
            if (!epGot && dur >= 20e-6) {
                bad++;
                Nrf24Burst b;
                b.utc = unixNow(); b.timeSec = nowSec(); b.durationUs = dur * 1e6; b.snrDb = snr;
                bursts.push_front(b);
                if (bursts.size() > kNrf24BurstsMax) bursts.pop_back();
            }
        }
    }

    float snrOf() const { return (float)(10 * std::log10(std::max(1e-3f, det.pe / det.limit(1) - 1))); }

    void startBurst(int64_t s) {
        nIn = (uint64_t)(s + 1);
        inB = true; below = 0; peak = det.pe; lastAbove = 0; bFrom = s; snr = snrOf();
        if (!epActive) { epActive = true; epGot = false; epStrong = false; epWeak.clear(); nBursts++; }
        lastBurstSec = nowSec();
        bufFrom = std::max<int64_t>(std::max<int64_t>(histFrom, 0), s + 1 - preRoll);
        preRaw = (int)(s + 1 - bufFrom);
    }

    // a power value inside a burst, at input sample s
    void inBurst(float p, int64_t s) {
        det.pe += (p - det.pe) * det.aPe;
        const int64_t in = s - bFrom;
        if (det.pe > peak) peak = det.pe;
        if (det.pe > 0.5f * peak) lastAbove = in;
        if ((in / det.hop & 63) == 0) { snr = 0.9f * snr + 0.1f * snrOf(); snrEma = snr; }
        const bool endless = (double)in >= kMaxBurstSec * fs;   // no frame is that long: a steady signal, or a higher noise level. It is the floor from now on.
        if (det.pe < det.limit(3)) below++; else below = 0;
        if (below < hold && !endless) return;
        nIn = (uint64_t)(s + 1);
        lastBurstSec = nowSec();
        endBurst();
        if (endless) det.nf = det.pe;
        det.quiet = 0;
    }

    // the power values of a chunk, the first at input sample s
    void detect(const float* p, int n, int64_t s) {
        for (int j = 0; j < n;) {
            if (inB) { inBurst(p[j], s + (int64_t)j * det.hop); j++; continue; }
            if (!det.init) {
                det.pe += (p[j] - det.pe) * det.aPe; det.nf = det.pe;
                if (++det.count > det.warm) det.init = true;
                j++; continue;
            }
            Det d = det;   // a copy the compiler can keep in registers
            const int from = j;
            bool fired = false;
            for (; j < n && !fired; j++) {
                if (p[j] == 0) {   // samples were lost, or a signal without any noise pauses
                    d.quiet = 0;
                    if (d.known) continue;
                }
                d.follow(p[j]);
                fired = d.pe > d.limit(6);
            }
            d.quiet += j - from;
            if (d.quiet > d.quietEnough) d.known = true;
            det.pe = d.pe; det.nf = d.nf; det.quiet = d.quiet; det.known = d.known;
            if (fired) startBurst(s + (int64_t)(j - 1) * det.hop);
        }
    }

    void process(const cf32* x, size_t n) {
        for (size_t at = 0; at < n;) {
            const int k = (int)std::min<size_t>(kChunk, n - at);
            if (histLen + k > (int)hist.size()) {   // what the filter, the pre-roll and the burst need goes to the front
                const int64_t end = histFrom + histLen, from = std::min(inB ? bufFrom : end, end - preRoll - det.taps - det.hop);
                const int drop = (int)(std::max(from, histFrom) - histFrom);
                std::memmove(static_cast<void*>(hist.data()), hist.data() + drop, (size_t)(histLen - drop) * sizeof(cf32));
                histFrom += drop; histLen -= drop;
            }
            cf32* in = hist.data() + histLen;
            std::memcpy(static_cast<void*>(in), x + at, (size_t)k * sizeof(cf32));
            const float* f = reinterpret_cast<const float*>(in);
            float e = gfskvec::energy(f, f + k, k);
            if (!std::isfinite(e)) { wifi::copyClean(x + at, (size_t)k, in); e = gfskvec::energy(f, f + k, k); }
            powAcc += e; powN += (uint64_t)k;
            histLen += k; at += (size_t)k;
            const int64_t end = histFrom + histLen;
            const int m = nextPower < end ? (int)((end - 1 - nextPower) / det.hop) + 1 : 0;
            if (m) {
                nrf24vec::bandPower(reinterpret_cast<const float*>(hist.data() + (nextPower - (det.taps - 1) - histFrom)), det.hop, det.cr.data(), det.ci.data(), 2 * det.taps, pw.data(), m);
                detect(pw.data(), m, nextPower);
                nextPower += (int64_t)m * det.hop;
            }
            nIn = (uint64_t)end;
        }
        if (inB) lastBurstSec = nowSec();
    }

    void publish() {
        const double t = nowSec();
        Nrf24Telemetry o;
        o.timeSec = t; o.inputRate = fs;
        o.dataValid = t - lastFrameSec < 30.0;
        o.state = o.dataValid ? 2 : (t - lastBurstSec < 30.0 ? 1 : 0);
        o.cfoHz = lastCfo; o.snrDb = snrEma;
        o.levelDb = powN ? (float)(10 * std::log10(powAcc / (double)powN + 1e-20)) : -200.f;
        powAcc = 0; powN = 0;
        o.blocksOk = ok; o.blocksBad = bad; o.bursts = nBursts; o.crc16Frames = n16; o.crc8Frames = n8; o.frames250 = nr[0]; o.frames1M = nr[1]; o.frames2M = nr[2];
        o.frames.assign(frames.begin(), frames.end());
        o.devices.assign(devices.begin(), devices.end());
        o.burstLog.assign(bursts.begin(), bursts.end());
        o.seq = ++seq;
        std::lock_guard<std::mutex> lk(telMu);
        pub = std::move(o);
    }
};

Nrf24Receiver::Nrf24Receiver() : p_(std::make_unique<Impl>()) {}
Nrf24Receiver::~Nrf24Receiver() = default;

void Nrf24Receiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->fs = r; p_->rebuild(); }
void Nrf24Receiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetHz) { p_->offsetHz = hz; if (p_->fs > 0) p_->rebuild(); } }
bool Nrf24Receiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->running; }
void Nrf24Receiver::reset() { std::lock_guard<std::mutex> lk(p_->mu); if (p_->fs > 0) p_->rebuild(); }
void Nrf24Receiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

void Nrf24Receiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    m.frames.clear(); m.devices.clear(); m.bursts.clear(); m.knownAddr.clear(); m.pending.clear();
    m.ok = m.bad = m.nBursts = m.n16 = m.n8 = 0; m.nr[0] = m.nr[1] = m.nr[2] = 0; m.lastFrameSec = m.lastBurstSec = -1e9;
    m.publish();
}

void Nrf24Receiver::feed(const cf32* x, size_t n) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    if (!m.running || n == 0) return;
    m.process(x, n);
    while ((double)m.nIn >= m.nextReport) {
        m.nextReport += 0.25 * m.fs;
        m.publish();
    }
}

void Nrf24Receiver::flush() {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->inB) p_->endBurst();
    p_->publish();
}

bool Nrf24Receiver::telemetry(Nrf24Telemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->telMu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}

ModeTuning nrf24Tuning() {
    ModeTuning t;
    t.stdMode = 212; t.id = "nrf24"; t.name = "nRF24L01";
    t.minMhz = 2400; t.maxMhz = 2526; t.defMhz = 2402;
    t.sampleRate = 8e6;
    t.basebandHz = 0;
    t.bandwidthMhz = 5;
    t.minSampleRate = 4e6;
    t.tuneOffsetHz = 1.5e6;   // the radio sits 1.5 MHz above the channel: the signal (+-1.3 MHz at 2 Mbit/s) stays clear of the DC spike
    return t;
}

} // namespace dect2
