// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN FAN monitor (see wisun_rx.h).
#include "wisun_simd.h"
#include "../dtr/dtr_fft.h"
#include "dect2/common/window.h"
#include "dect2/wirecap/wire.h"
#include "dect2/wisun/wisun_rx.h"
#include "dect2/voicekeys/voice_keys.h"
#include "dect2/results/results_io.h"
#include "dect2/wisun/wisun_proto.h"
#include "dect2/wisun/wisun_tel.h"
#include "dect2/zigbee/zigbee_proto.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <mutex>
#include <unordered_map>
#include <vector>
#include "dect2/common/bits.h"
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr double kPass = 150e3, kMinBase = 625e3;   // a channel's signal lies within kPass of its centre (offset included); its own rate: kMinBase at least
constexpr double kStepSec = 100e-6;       // the detector looks at the channels' powers once in this time
constexpr int kLooks = 4;                 // spectra per step
constexpr int kBack = 2;                  // a burst is read from this many steps before the one it was seen in
constexpr double kWaitBits = 90;          // only a burst that lasts this many bits is read (the shortest frame has 120)
constexpr int kGone = 4;                  // quiet steps that end a burst
constexpr float kRise = 4.5f, kFall = 2.5f;   // over the floor (which lies near half of the noise's mean): a burst; still a burst
constexpr float kStruck = 2.5f;            // the quiet part of the whole input this far over the channels' floors (it lies near 1.3): not a channel, everything has risen
constexpr int kStrikeMax = 4;              // steps that such a rise may last to be an impulse (ignition, a switch); longer: the noise itself has risen
constexpr int kReadMax = 32;               // channels read at the same time at most (all 400 kHz channels of the ANZ band): a wide signal of another system does not stop the receiver
constexpr int64_t kLasting = 5000;        // steps (0.5 s): longer than any frame
constexpr float kFloorMin = 1e-9f;        // -90 dBFS: no radio is this quiet; a noiseless input (tests) does not make every sidelobe a burst
constexpr int kShare = 2;                 // from this many channels read at the same time on they are taken out of one shared transform
constexpr int kPhases = 8;                // sample phases the start-of-frame search tries
constexpr int kSearchBits = 512;          // how far into a burst the start of frame is looked for (bits)

using cf = std::complex<float>;

// A windowed-sinc low-pass (Blackman), unity gain at 0 Hz; fc in cycles per sample
std::vector<float> lowpass(int n, double fc) {
    std::vector<float> h((size_t)n);
    double sum = 0;
    for (int i = 0; i < n; i++) {
        const double m = i - (n - 1) / 2.0;
        const double s = m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m);
        const double w = 0.42 - 0.5 * std::cos(2 * kPi * i / (n - 1)) + 0.08 * std::cos(4 * kPi * i / (n - 1));
        h[(size_t)i] = (float)(s * w);
        sum += s * w;
    }
    for (float& v : h) v = (float)(v / sum);
    return h;
}

// A colour index for a node (the hop chart): its EUI-64 hashed
int colourOf(uint64_t e) { e ^= e >> 29; e *= 0xBF58476D1CE4E5B9ull; e ^= e >> 32; return (int)(e % 12); }
}

struct WisunReceiver::Impl {
    std::mutex mu;
    std::function<void(const std::string&)> log;
    double rateSet = 0, offsetSet = 0;
    std::string regionSet;                // under mu
    std::atomic<bool> resetReq{true}, clearReq{false};
    std::atomic<double> centerHz{0}, dialHz{0};

    double rate = 0, offset = 0;
    double centreAbs = 0;                 // the radio's centre, Hz (the channels' reference)
    std::string region = "ANZ";
    int64_t nIn = 0;

    // ---- the detector and the channels. Once a step (kStepSec) a few short spectra give every channel's power, and that is all a channel at rest costs. Where a
    // burst has lasted long enough to be a frame, the channel is taken out of the input kept in xr, xi at its own rate from before the burst's start, its bit
    // rates look for the start of a frame, and the frame is read up to its length. Everything counts in samples of the input: the caller's blocks do not matter.
    std::vector<float> xr, xi;            // the input (split) from sample xBase on, xHave of it
    int64_t xBase = 0;
    size_t xHave = 0, xKeep = 0;          // samples that stay for a burst's start
    int H = 0, nFft = 0;                  // samples per step, points of a spectrum
    int64_t stepNo = 0;
    dtr::PowerFft fft;
    std::vector<float> win, wr, wi, pw, spec, sorted;
    int D1 = 1, N1 = 0, taps = 0;         // the channel filter: decimation, length, length with the padding
    double outRate = 0;                   // a channel's rate
    std::vector<float> proto;
    int reading = 0;                      // channels in Search or Frame
    // The channel filter by fast convolution: spectra of the input from every hop-th sample on, each worked out once and kept for all the channels, of which
    // a channel takes the points around its centre and transforms them back at its own rate. nBig 0: a rate this is not for
    int nBig = 0, hop = 0, nBack = 0, fromBlock = 0;   // points; samples from block to block; points of the way back; a channel's samples from a block
    dtr::PowerFft big, back;
    struct Block { int64_t no = -1; std::vector<float> re, im; };
    std::vector<Block> blocks;
    std::vector<size_t> backRow;
    std::vector<float> backC, ya, yb, ta, tb;
    int struck = 0;                       // steps in a row up to the last one that an impulse covered
    std::vector<float> now, floors;       // the channels' powers in this step; room for the median of the floors

    // One bit rate's chain: a channel through a low-pass of the signal's own width, about 5 samples per bit or less, the phase change per sample, smoothed
    struct Rate {
        int br = 0;
        double h = 0.5;                   // modulation index (50 kbit/s: 1)
        int decim = 1;
        int box = 1;                      // samples the smoothing takes
        double sps = 0;
        std::vector<float> lp;            // padded with zeros to a multiple of 8
        int lpLen = 0;
    };
    std::vector<Rate> rateDefs;
    struct Demod {
        const Rate* r = nullptr;
        size_t from = 0;                  // the channel sample its first output belongs to
        std::vector<float> f, g;          // phase change per output, smoothed; kPadF values ahead
        std::vector<double> cum{0.0};     // sums of g
        float yr = 0, yi = 0;
        double shiftHz = 0;               // carrier offset already mixed out ahead of the filter
        // the search for the start of the frame: position (bit x kPhases + phase), the last 64 bits of each phase
        int q = 0; uint64_t reg[kPhases] = {};
        int qFound = -1; double bestT = 0, bestScore = 0; bool coded = false;
        bool over = false;
        size_t n() const { return g.size(); }
    };
    enum State : uint8_t { Idle, Wait, Search, Read, Busy };   // Busy: a signal that is no frame, until it ends or something stronger comes

    struct Chan {
        double mhz = 0;
        double offHz = 0;                 // from the radio's centre
        int grid = 0;                     // index into the band plan's channel list (allMhz)
        double apart = 1e9;               // to the nearest other channel, Hz
        std::vector<wisun::PhyRate> rates;   // the FSK modes to try, fastest first (the ones this receiver demodulates)
        std::vector<const Rate*> defs;
        std::vector<std::pair<int, float>> meas;   // spectrum positions and weights that make its power
        std::vector<float> hc, hs;        // the channel filter turned to its centre (made at its first burst)
        std::vector<int> toPoint;         // the shared transform: the point of the way back each of its points belongs to, where it stands, its factors
        std::vector<size_t> bigRow;
        std::vector<float> bigC, turnC, turnS;   // (and the turn of its samples down to 0 Hz inside a block)
        int wait = 1;                     // steps a burst has to last
        // running
        State st = Idle;
        float floor = 0, last = 0, level = 0;
        int64_t trig = 0, notBefore = 0;
        int up = 0, quiet = 0;
        int64_t start = 0;                // input sample of the first output's filter
        std::vector<float> zr, zi;        // the channel since then, kPadZ zeros ahead
        std::vector<Demod> dem;           // Search: one per rate; Read: the one that found a frame
        double tSfd = 0;
        size_t need = 0;                  // Read: channel samples to have before going on
    };
    static constexpr size_t kPadZ = 512, kPadF = 16;
    std::vector<Chan> chans;
    std::vector<double> allMhz;           // every channel centre of the band plan, every spacing, in order
    static constexpr int kMaxBitRate = 150000;   // 200 and 300 kbit/s (600 kHz channels) need more than a bin

    // results
    WisunTelemetry tel, pub;
    std::unordered_map<uint16_t, size_t> panIdx;
    std::unordered_map<uint64_t, size_t> nodeIdx;
    std::map<std::pair<uint64_t, uint64_t>, size_t> linkIdx;
    double power = 0; int64_t nPower = 0;
    double nextReport = 0, lastGood = -100;
    double snrAvg = 0;
    double nextPps = 1; int ppsAcc = 0;
    double busySec = 0, busyFrom = 0;     // processing time since the last report, and the signal time it covers
    // the last frames decoded (a burst seen by two bins, or tried on two channels, is kept once)
    struct Recent { double sec; uint32_t crc; };
    std::vector<Recent> recent;           

    struct Out {
        std::vector<uint8_t> psdu;
        bool fcs2 = false;
        int br = 0;
        float rssi = 0, snr = 0;
        double sec = 0, cfo = 0;
    };

    void modeSwitch(uint16_t v) {
        tel.modeSwitches++;
        // the PHY operating mode the frame switches to: bits 3 - 10 after the MS bit (as sent)
        const int mode = (v >> 5) & 0xFF;
        bool found = false;
        for (auto& m : tel.switchModes) if (m.first == mode) { m.second++; found = true; }
        if (!found && tel.switchModes.size() < 16) tel.switchModes.push_back({mode, 1});
    }
    void take(const Out& o, const Chan& ch) {
        snrAvg = tel.blocksOk == 0 ? o.snr : 0.8 * snrAvg + 0.2 * o.snr;
        tel.cfoHz = o.cfo;
        accept(o.psdu, o.fcs2, ch, o.br, o.rssi, o.snr, o.sec);
    }

    double sigSec() const { return rate > 0 ? nIn / rate : 0; }

    // ---------------------------------------------------------------- set-up

    // regionAsked: the band plan's id as set (a copy taken under mu), "" by the frequency
    void setup(const std::string& regionAsked) {
        chans.clear();
        xBase = 0; xHave = 0; stepNo = 0; reading = 0; struck = 0;
        if (rate <= 0) return;
        // the detector: spectra of 50 - 100 kHz per point (64 points at least), kLooks of them spread over a step
        nFft = 64;
        while (rate / nFft > 100e3) nFft *= 2;
        H = (int)std::lround(rate * kStepSec / kLooks) * kLooks;
        fft.init(nFft);
        win.resize((size_t)nFft); wr = wi = win; pw = spec = win; sorted = win;
        double w2 = 0;
        for (int i = 0; i < nFft; i++) { const double w = 0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / nFft); win[(size_t)i] = (float)w; w2 += w * w; }
        for (float& w : win) w = (float)(w / std::sqrt(w2 * nFft * kLooks));   // the points' powers add up to the input's
        // the channel filter: flat over kPass, 70 dB down where the channel's own rate folds onto it (Kaiser)
        D1 = std::max(1, (int)(rate / kMinBase));
        outRate = rate / D1;
        const double pass = std::min(kPass, 0.4 * outRate);        // an input of less than 375 kHz has no room for more
        N1 = (int)std::ceil(62 / (14.36 * (outRate - 2 * pass) / rate)) | 1;
        taps = (N1 + 15) & ~15;
        proto.assign((size_t)taps, 0.f);
        {
            const double beta = 6.76, fc = 0.5 / D1, c0 = (N1 - 1) / 2.0;
            std::vector<double> h((size_t)N1);
            double sum = 0;
            for (int i = 0; i < N1; i++) {
                const double m = i - c0, x = m / (c0 + 1);
                h[(size_t)i] = (m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m)) * window::besselI0(beta * std::sqrt(1 - x * x));
                sum += h[(size_t)i];
            }
            for (int i = 0; i < N1; i++) proto[(size_t)i] = (float)(h[(size_t)i] / sum);
        }
        nBig = 0;
        if (D1 >= 8 && (D1 & (D1 - 1)) == 0) {
            nBig = 64 * D1;
            while (nBig < 4 * taps) nBig *= 2;
            nBack = nBig / D1; fromBlock = (nBig - taps) / D1 + 1; hop = fromBlock * D1;
            big.init(nBig); back.init(nBack);
            blocks.assign(32, Block{});         // back to the start of the longest wait, 27 of them
            backRow.clear(); backC.clear();
            for (int k = 0; k < fromBlock; k++) { backRow.push_back(back.row(k)); factors(backC, {1.0, 0.0}, k, nBack); }
            ta.resize((size_t)nBack); tb = ya = yb = ta;
        }
        // the band plan (the one asked for, else the one for this frequency) and all its channel centres
        const double c = centreAbs;
        const wisun::BandPlan* bp = !regionAsked.empty() ? wisun::bandPlan(regionAsked) : nullptr;
        if (!bp) bp = &wisun::bandPlanFor(c / 1e6);
        region = bp->id;
        const auto plans = wisun::plansOf(region);
        allMhz.clear();
        for (const auto& p : plans)
            for (int k = 0; k < p.channels; k++) if (wisun::channelUsable(p, k)) allMhz.push_back(wisun::channelMhz(p, k));
        std::sort(allMhz.begin(), allMhz.end());
        allMhz.erase(std::unique(allMhz.begin(), allMhz.end(), [](double x, double y) { return std::fabs(x - y) < 1e-6; }), allMhz.end());
        // the channels inside the coverage, 
        const double edge = 0.45 * rate;
        double lo = 1e30, hi = 0;
        for (int g = 0; g < (int)allMhz.size(); g++) {
            const double mhz = allMhz[(size_t)g];
            const double off = mhz * 1e6 - c;
            if (c <= 0 || std::fabs(off) > edge) continue;
            if (std::fabs(off) + 100e3 > 0.5 * rate) continue;
            Chan ch;
            ch.mhz = mhz; ch.grid = g; ch.offHz = off;
            double half = 0.1;
            for (const auto& p : plans) {
                const int n = wisun::channelOf(p, mhz);
                if (n < 0 || std::fabs(wisun::channelMhz(p, n) - mhz) > 1e-6) continue;
                half = std::max(half, p.spacingKhz / 2000.0);
                for (const wisun::PhyRate& r : p.rates) {
                    if (r.bitRate <= 0 || r.bitRate > kMaxBitRate) continue;
                    bool have = false;
                    for (const auto& x : ch.rates) have |= x.bitRate == r.bitRate && x.modIndex == r.modIndex;
                    if (!have) ch.rates.push_back(r);
                }
            }
            std::sort(ch.rates.begin(), ch.rates.end(), [](const wisun::PhyRate& x, const wisun::PhyRate& y) { return x.bitRate > y.bitRate; });
            if (ch.rates.empty()) continue;
            chans.push_back(ch);
            lo = std::min(lo, mhz - half); hi = std::max(hi, mhz + half);
        }
        setupRates();
        tel.region = region;
        tel.bandName = bp->name;
        tel.bandLoMhz = bp->loMhz; tel.bandHiMhz = bp->hiMhz;
        tel.loMhz = chans.empty() ? 0 : lo; tel.hiMhz = chans.empty() ? 0 : hi;
        // told as before: the input in parts about as wide as what a channel is taken out with (250 - 500 kHz). The detector's own spectrum is finer
        int parts = 4;
        while (rate / (parts * 2) >= 250e3 && parts < 1024) parts *= 2;
        tel.bins = parts; tel.binKhz = rate / parts / 1e3;
        tel.channelsCovered = (int)chans.size();
        if (tel.chanMhz != allMhz) { tel.chanMhz = allMhz; tel.perChannel.assign(allMhz.size(), 0); }
    }

    // The tables and the frame log stay through resets: Clear and a loaded file reach the feed thread's copy through these requests (mu), and the
    // published report at once
    bool resClear = false, resLoad = false;
    WisunTelemetry loaded;
    double loadedAt = 0;
    static void moveLists(WisunTelemetry& to, WisunTelemetry& from) {
        to.pans = std::move(from.pans); to.nodes = std::move(from.nodes); to.links = std::move(from.links); to.log = std::move(from.log);
        to.hops = std::move(from.hops);
        from.pans.clear(); from.nodes.clear(); from.links.clear(); from.log.clear(); from.hops.clear();
    }
    static void shiftTimes(WisunTelemetry& t, double dt) {
        for (auto& p : t.pans) { p.firstSec += dt; p.lastSec += dt; }
        for (auto& d : t.nodes) { d.firstSec += dt; d.lastSec += dt; }
        for (auto& l : t.links) l.lastSec += dt;
        for (auto& f : t.log) f.sec += dt;
        for (auto& h : t.hops) h.sec += dt;
    }
    void takeRequests() {   // feed thread
        std::lock_guard<std::mutex> lk(mu);
        if (!resClear && !resLoad) return;
        if (resClear) { WisunTelemetry e; moveLists(tel, e); resClear = false; }
        if (resLoad) { shiftTimes(loaded, tel.timeSec - loadedAt); moveLists(tel, loaded); resLoad = false; }
        reindex();
    }
    void resetState() {
        std::string regionAsked;
        {
            std::lock_guard<std::mutex> lk(mu);
            rate = rateSet; offset = offsetSet;
            regionAsked = regionSet;   // setRegion() writes it from the interface thread
            const double c = centerHz.load(), d = dialHz.load();
            centreAbs = c > 0 ? c : (d > 0 ? d - offset : wisunTuning().defMhz * 1e6);
        }
        recent.clear();
        setup(regionAsked);
        nIn = 0;
        power = 0; nPower = 0; nextReport = 0.25 * rate; lastGood = -100;
        tel.inputRate = rate;
        shiftTimes(tel, -tel.timeSec);    // the lists stay (clearResults): the clock starts again
        tel.timeSec = 0;
        nextPps = rate > 0 ? rate : 1; ppsAcc = 0;
        tel.ppsHist.clear(); tel.pps = 0;
        busySec = 0; busyFrom = 0;
    }

    void clearAll() {
        const uint64_t seq = tel.seq;
        WisunTelemetry fresh;
        fresh.seq = seq; fresh.inputRate = rate;
        fresh.region = tel.region; fresh.loMhz = tel.loMhz; fresh.hiMhz = tel.hiMhz; fresh.bins = tel.bins; fresh.binKhz = tel.binKhz;
        fresh.channelsCovered = tel.channelsCovered; fresh.chanMhz = tel.chanMhz; fresh.bandName = tel.bandName;
        fresh.bandLoMhz = tel.bandLoMhz; fresh.bandHiMhz = tel.bandHiMhz;
        fresh.perChannel.assign(tel.perChannel.size(), 0);
        tel = std::move(fresh);
        panIdx.clear(); nodeIdx.clear(); linkIdx.clear();
        snrAvg = 0;
        nextPps = rate > 0 ? (double)nIn + rate : 1; ppsAcc = 0;
    }

    // ---------------------------------------------------------------- the detector and the channels

    void input(const cf32* x, size_t n) {
        while (n) {
            const int64_t want = (stepNo + 1) * H + nFft + taps;      // the end of the input this step needs
            const size_t k = std::min(n, (size_t)(want - (xBase + (int64_t)xHave)));
            if (xHave + k + 16 > xr.size()) {                         // full: the last xKeep samples to the front
                const size_t drop = xHave - std::min(xHave, xKeep);
                std::copy(xr.begin() + (ptrdiff_t)drop, xr.begin() + (ptrdiff_t)xHave, xr.begin());
                std::copy(xi.begin() + (ptrdiff_t)drop, xi.begin() + (ptrdiff_t)xHave, xi.begin());
                xBase += (int64_t)drop; xHave -= drop;
            }
            float* a = xr.data() + xHave; float* b = xi.data() + xHave;
            wisun::splitClean(reinterpret_cast<const float*>(x), a, b, (int)k);
            power += (double)ble::energy(a, (int)k) + (double)ble::energy(b, (int)k);
            xHave += k; x += k; n -= k;
            if (xBase + (int64_t)xHave == want) step();
        }
    }

    void step() {
        const size_t at = (size_t)(stepNo * H - xBase);
        std::fill(spec.begin(), spec.end(), 0.f);
        for (int l = 0; l < kLooks; l++) {
            const size_t o = at + (size_t)(l * (H / kLooks));
            wisun::window(win.data(), xr.data() + o, xi.data() + o, wr.data(), wi.data(), nFft);
            fft.run(wr.data(), wi.data(), pw.data());
            wisun::addTo(spec.data(), pw.data(), nFft);
        }
        float base = -1;                  // the level of the whole input's quiet part, in a channel's width: worked out when a channel rises
        auto quietLevel = [&] {
            if (base >= 0) return base;
            sorted = spec;
            const auto q = sorted.begin() + nFft / 4;
            std::nth_element(sorted.begin(), q, sorted.end());
            return base = *q * (float)(2 * kBand / (rate / nFft));
        };
        const int64_t end = xBase + (int64_t)xHave;
        now.resize(chans.size());
        bool jump = false;                // a channel is suddenly stronger: a burst's start or an impulse
        for (size_t i = 0; i < chans.size(); i++) {
            const Chan& c = chans[i];
            float p = 0;
            for (const auto& m : c.meas) p += spec[(size_t)m.first] * m.second;
            now[i] = p;
            jump |= p > std::max(c.floor, kFloorMin) * kRise && p > 2 * c.last;
        }
        // An impulse lifts every channel for a step or two. What the channels do meanwhile is not seen: they stay as they are, or their floors would follow
        // the impulse and leave them deaf for many milliseconds, and a search would start again in the middle of a frame
        if (jump && stepNo > 0 && struck < kStrikeMax && quietLevel() > kStruck * middleFloor()) {
            struck++;
            for (Chan& c : chans) {
                if (c.st == Wait) { c.up += c.last > std::max(c.floor, kFloorMin) * kFall; waited(c, c.last); }
                if (c.st == Search || c.st == Read) { read(c, end, false); if (c.st == Busy) busyFromNow(c, c.last); }
            }
            stepNo++;
            return;
        }
        for (size_t i = 0; i < chans.size(); i++) {
            Chan& c = chans[i];
            const float p = now[i];
            if (stepNo == 0) { c.floor = std::min(p, quietLevel()); c.last = p; }
            const float pf = 0.5f * (p + c.last), fl = std::max(c.floor, kFloorMin);
            c.last = p;
            const bool gone = pf < fl * kFall;
            // the floor does not learn from a burst, or the channel would be deaf to a weak answer after it: only from one that lasts (a carrier)
            const bool learns = c.st == Idle ? std::max(p, pf) <= fl * kRise : c.st == Busy && stepNo - c.trig > kLasting;
            if (pf < c.floor ? c.st == Idle || c.st == Busy : learns) c.floor += (pf - c.floor) * (pf < c.floor ? 1.f / 16 : 1.f / 1000);
            if (c.st == Busy) {
                if (gone) c.st = Idle;
                else if (pf > 3 * c.level) rise(c);
                else c.level += (pf - c.level) * (1.f / 16);
            } else if (c.st == Idle) {
                if (std::max(p, pf) > fl * kRise && stepNo > c.notBefore) {
                    // when the noise itself has risen (the radio's gain), the quiet part of the whole input tells
                    if (std::max(p, pf) > 0.8f * quietLevel() * kRise) rise(c);
                    else c.floor = std::max(c.floor, 0.5f * quietLevel());
                }
            }
            if (c.st == Wait) {
                c.up += p > fl * kFall;
                if (gone && stepNo - c.trig + 1 > 2) c.st = Idle;
                else waited(c, pf);
            }
            // what is searched was a steady carrier (the radio's DC) and a frame comes on top of it: from the start again, or the search ends inside the frame
            if (c.st == Search && pf > 3 * c.level) { reading--; rise(c); }
            if (c.st == Search || c.st == Read) {
                c.quiet = gone ? c.quiet + 1 : 0;
                read(c, end, c.quiet >= kGone);
                if (c.st == Busy) { busyFromNow(c, pf); if (c.quiet >= kGone) c.st = Idle; }
            }
        }
        struck = 0;
        stepNo++;
    }
    // (a burst that shows right after an impulse may have started under it)
    void rise(Chan& c) { c.st = Wait; c.trig = stepNo - struck; c.up = struck; }
    // In Wait: a burst that has lasted long enough is read
    void waited(Chan& c, float level) {
        const int64_t n = stepNo - c.trig + 1;
        if (n < c.wait) return;
        if (c.up * 4 < 3 * n) c.st = Idle;
        else if (reading >= kReadMax) { tel.dropped++; busyFromNow(c, level); }
        else { begin(c); c.level = level; }
    }
    float middleFloor() {
        floors.clear();
        for (const Chan& c : chans) floors.push_back(std::max(c.floor, kFloorMin));
        const auto m = floors.begin() + (ptrdiff_t)(floors.size() / 2);
        std::nth_element(floors.begin(), m, floors.end());
        return *m;
    }
    static void busyFromNow(Chan& c, float pf) { c.st = Busy; c.level = pf; }

    // The 8 lanes' factors g e^(-j 2 pi k l / n), real parts first
    static void factors(std::vector<float>& to, std::complex<double> g, int k, int n) {
        std::complex<double> w[8];
        for (int l = 0; l < 8; l++) w[l] = g * std::polar(1.0, -2 * kPi * ((int64_t)k * l % n) / n);
        for (const auto& v : w) to.push_back((float)v.real());
        for (const auto& v : w) to.push_back((float)v.imag());
    }
    void sharedFactors(Chan& c) {
        const double c0 = (N1 - 1) / 2.0, stop = 1.05 * (outRate - std::min(kPass, 0.4 * outRate)) / rate, at = c.offHz / rate;
        for (int k = (int)std::ceil((at - stop) * nBig); k <= (int)std::floor((at + stop) * nBig); k++) {
            const double nu = (double)k / nBig - at;
            double g = proto[(size_t)(N1 / 2)];
            for (int i = 0; i < N1 / 2; i++) g += 2 * proto[(size_t)i] * std::cos(2 * kPi * nu * (i - c0));
            const int f = ((k % nBig) + nBig) % nBig;
            c.toPoint.push_back(f % nBack); c.bigRow.push_back(big.row(f));
            factors(c.bigC, g / nBig * std::polar(1.0, 2 * kPi * nu * c0), f, nBig);   // (g may be negative)
        }
        for (int k = 0; k < fromBlock; k++) {
            const double a = -2 * kPi * std::remainder(c.offHz / outRate * k, 1.0);
            c.turnC.push_back((float)std::cos(a)); c.turnS.push_back((float)std::sin(a));
        }
    }
    // The channel's samples from number k0 of block no on into a, b; the block is there in full
    void fromShared(Chan& c, int64_t no, int k0, int cnt, float* a, float* b) {
        Block& s = blocks[(size_t)(no % (int64_t)blocks.size())];
        if (s.no != no) {
            const auto o = (ptrdiff_t)(no * hop - xBase);
            s.re.assign(xr.begin() + o, xr.begin() + o + nBig); s.im.assign(xi.begin() + o, xi.begin() + o + nBig);
            big.lanesOnly(s.re.data(), s.im.data());
            s.no = no;
        }
        if (c.toPoint.empty()) sharedFactors(c);
        const int n = (int)c.toPoint.size();
        if (ta.size() < (size_t)n) { ta.resize((size_t)n); tb.resize((size_t)n); }
        wisun::points(s.re.data(), s.im.data(), c.bigRow.data(), c.bigC.data(), ta.data(), tb.data(), n);
        std::fill(ya.begin(), ya.end(), 0.f); std::fill(yb.begin(), yb.end(), 0.f);
        for (int i = 0; i < n; i++) { ya[(size_t)c.toPoint[(size_t)i]] += ta[(size_t)i]; yb[(size_t)c.toPoint[(size_t)i]] += tb[(size_t)i]; }
        back.lanesOnly(yb.data(), ya.data());      // real and imaginary parts swapped, before and after: the inverse
        wisun::points(yb.data(), ya.data(), backRow.data() + k0, backC.data() + 16 * k0, b, a, cnt);
    }

    void begin(Chan& c) {
        if (c.hc.empty()) {
            c.hc.assign((size_t)taps, 0.f); c.hs = c.hc;
            for (int i = 0; i < N1; i++) {
                const double a = 2 * kPi * std::remainder(c.offHz / rate * i, 1.0);
                c.hc[(size_t)i] = (float)(proto[(size_t)i] * std::cos(a)); c.hs[(size_t)i] = (float)(proto[(size_t)i] * std::sin(a));
            }
        }
        c.st = Search; c.quiet = 0; reading++;
        tel.bursts++;
        c.start = std::max({(int64_t)0, (c.trig - kBack) * H, c.notBefore > 0 ? c.start + (int64_t)c.need * D1 : 0, xBase});
        if (nBig) c.start = (c.start + D1 - 1) / D1 * D1;          // where the blocks have a sample of the channel
        c.need = 0; c.notBefore = 0;
        c.zr.assign(kPadZ, 0.f); c.zi = c.zr;
        c.dem.clear();
        for (const Rate* r : c.defs) c.dem.push_back(demod(r, 0));
    }
    static Demod demod(const Rate* r, size_t from) {
        Demod d; d.r = r; d.from = from; d.f.assign(kPadF, 0.f);
        return d;
    }

    // Takes the channel out of the input up to sample `end` (out of the shared transform: as far as its blocks are complete, unless all) and goes on with
    // what it is at. last: the burst is over
    void read(Chan& c, int64_t end, bool last, bool all = false) {
        size_t have = c.zr.size() - kPadZ;
        while (nBig && reading >= kShare) {
            const int64_t s = c.start + (int64_t)have * D1, no = s / hop;
            if (no * hop < xBase || no * hop + nBig > end) break;
            const int k0 = (int)((s - no * hop) / D1), cnt = fromBlock - k0;
            c.zr.resize(kPadZ + have + (size_t)cnt); c.zi.resize(c.zr.size());
            float* a = c.zr.data() + kPadZ + have; float* b = c.zi.data() + kPadZ + have;
            fromShared(c, no, k0, cnt, a, b);
            const double at0 = -2 * kPi * std::remainder(c.offHz / outRate * (double)((int64_t)have - k0), 1.0);
            wisun::turnBy(a, b, c.turnC.data() + k0, c.turnS.data() + k0, (float)std::cos(at0), (float)std::sin(at0), cnt);
            have += (size_t)cnt;
        }
        if (nBig && reading >= kShare && !last && !all && (c.start + (int64_t)have * D1) / hop * hop >= xBase) end = 0;   // the rest with the next block
        const int64_t room = end - taps - c.start;
        const size_t to = std::max(have, room < 0 ? 0 : (size_t)(room / D1) + 1);
        if (to > have) {
            const size_t cnt = to - have;
            c.zr.resize(kPadZ + to); c.zi.resize(kPadZ + to);
            float* a = c.zr.data() + kPadZ + have; float* b = c.zi.data() + kPadZ + have;
            const size_t o = (size_t)(c.start + (int64_t)have * D1 - xBase);
            wisun::take(c.hc.data(), c.hs.data(), taps, xr.data() + o, xi.data() + o, D1, a, b, (int)cnt);
            turn(a, b, cnt, c.offHz / outRate, have);
        }
        const State was = c.st;
        if (c.st == Search) search(c);
        if (c.st == Read && (to >= c.need || last)) readFrame(c, last);
        if (last && (c.st == Search || c.st == Read)) c.st = Busy;
        if (was != c.st && c.st != Read) reading--;
    }
    // cnt samples, the first of them number `at`, mixed down by cyc cycles per sample
    static void turn(float* a, float* b, size_t cnt, double cyc, size_t at) {
        const double w = -2 * kPi * std::remainder(cyc, 1.0);
        const std::complex<double> st = std::polar(1.0, w);
        for (size_t i = 0; i < cnt;) {
            std::complex<double> lo = std::polar(1.0, -2 * kPi * std::remainder(cyc * (double)(at + i), 1.0));
            for (const size_t e = std::min(cnt, i + 256); i < e; i++) {
                const float c = (float)lo.real(), s = (float)lo.imag(), u = a[i], v = b[i];
                a[i] = u * c - v * s; b[i] = u * s + v * c;
                lo *= st;
            }
        }
    }

    void setupRates() {
        // one chain for each FSK mode the band plan's channels carry
        rateDefs.clear();
        for (const Chan& ch : chans)
            for (const wisun::PhyRate& pr : ch.rates) {
                bool have = false;
                for (const Rate& x : rateDefs) have |= x.br == pr.bitRate && x.h == pr.modIndex;
                if (have) continue;
                Rate r;
                r.br = pr.bitRate; r.h = pr.modIndex;
                const int br = r.br;
                r.decim = std::max(1, (int)std::floor(outRate / (br * 5.0)));
                const double cut = r.h * br / 2 + 0.35 * br;   // the deviation and most of the modulation's own width
                r.lpLen = std::min((int)kPadZ - 1, std::max(31, (int)(5.5 * outRate / (0.6 * cut)))) | 1;
                r.lp = lowpass(r.lpLen, cut / outRate);
                r.lp.resize((size_t)((r.lpLen + 7) & ~7), 0.f);
                r.sps = outRate / r.decim / br;
                r.box = std::max(1, (int)std::floor(r.sps));
                rateDefs.push_back(std::move(r));
            }
        // what the channels keep: pointers into rateDefs (complete now), the spectrum points within kBand of the centre
        int longest = 1;
        const double bw = rate / nFft, stepSec = H / rate;
        for (Chan& c : chans) {
            for (const auto& pr : c.rates) for (const Rate& x : rateDefs) if (x.br == pr.bitRate && x.h == pr.modIndex) c.defs.push_back(&x);
            for (int k = (int)std::floor((c.offHz - kBand) / bw); k <= (int)std::ceil((c.offHz + kBand) / bw); k++) {
                const double lo = std::max(c.offHz - kBand, (k - 0.5) * bw), hi = std::min(c.offHz + kBand, (k + 0.5) * bw);
                if (hi > lo) c.meas.push_back({fft.at(((k % nFft) + nFft) % nFft), (float)((hi - lo) / bw)});
            }
            for (const Chan& o : chans) if (&o != &c) c.apart = std::min(c.apart, std::fabs(o.offHz - c.offHz));
            c.wait = std::max(3, (int)(kWaitBits / c.rates.front().bitRate / stepSec));
            longest = std::max(longest, c.wait);
        }
        xKeep = (size_t)((longest + kBack + kStrikeMax + 3) * H + nFft + 2 * taps);
        xr.assign(2 * xKeep + (size_t)(2 * H + 16), 0.f); xi = xr;
    }
    static constexpr double kBand = 80e3;

    // The chain over the channel's samples zr, zi (kPadZ ahead of the first) as far as they go, `most` outputs at most
    static void extend(Demod& d, const std::vector<float>& zr, const std::vector<float>& zi, size_t most) {
        const Rate& r = *d.r;
        const size_t len = zr.size() - kPadZ, D = (size_t)r.decim, n0 = d.n();
        const size_t all = std::min(most, len > d.from + 8 ? (len - 8 - d.from - 1) / D + 1 : 0);   // 8: the vector reads beyond the filter's end
        if (all <= n0) return;
        const size_t cnt = all - n0;
        float yr[257], yi[257];
        d.f.resize(kPadF + all); d.g.resize(all); d.cum.resize(all + 1);
        for (size_t i = 0; i < cnt; i += 256) {
            const int k = (int)std::min<size_t>(256, cnt - i);
            const size_t o = kPadZ + d.from + (n0 + i) * D + 1 - (size_t)r.lpLen;
            yr[0] = d.yr; yi[0] = d.yi;
            ble::decimate(r.lp.data(), (int)r.lp.size(), zr.data() + o, zi.data() + o, (int)D, yr + 1, yi + 1, k);
            wisun::phaseStep(yr + 1, yi + 1, d.f.data() + kPadF + n0 + i, k);
            d.yr = yr[k]; d.yi = yi[k];
        }
        if (n0 == 0) d.f[kPadF] = 0;
        wisun::boxMean(d.f.data() + kPadF + n0, d.g.data() + n0, r.box, (int)cnt);
        for (size_t i = n0; i < all; i++) d.cum[i + 1] = d.cum[i] + d.g[i];
    }

    static float at(const std::vector<float>& g, double t) {
        if (t < 0) return g.empty() ? 0.f : g[0];
        const size_t i = (size_t)t;
        if (i + 1 >= g.size()) return g.empty() ? 0.f : g.back();
        const float fr = (float)(t - (double)i);
        return g[i] * (1 - fr) + g[i + 1] * fr;
    }

    // The start-of-frame delimiter at each sample phase; the slicing level: the mean over the 16 bits before. True once found (bestT) and the
    // phases of one more bit are compared; over: not within kSearchBits
    static bool findStart(Demod& d) {
        const double sps = d.r->sps, t0 = (d.r->box - 1) / 2.0, win = 16 * sps;
        const std::vector<float>& g = d.g;
        for (;; d.q++) {
            if (d.qFound >= 0 && d.q >= d.qFound + kPhases) return true;
            if (d.q >= kSearchBits * kPhases) { d.over = d.qFound < 0; return !d.over; }
            const double t = t0 + d.q * sps / kPhases;
            if (t + 1 >= (double)g.size()) return false;
            const size_t e = (size_t)t, s = (size_t)std::max(0.0, t - win);
            const double m = e > s ? (d.cum[e] - d.cum[s]) / (double)(e - s) : 0.0;
            uint64_t& reg = d.reg[d.q % kPhases];
            reg = reg << 1 | (g[e] > m ? 1u : 0u);
            if (d.q < 40 * kPhases) continue;
            // 24 bits of the 0101 preamble before the delimiter, 3 of them wrong at most (a weak frame off the channel's centre): random bits
            // (other systems' bursts) pass both once in 14 million
            if (bits::popcount32((uint32_t)((reg >> 16) & 0xFFFFFF) ^ 0x555555u) > 3) continue;
            const bool u = bits::popcount32((uint32_t)(reg & 0xFFFF) ^ wisun::kSfdUncoded) <= 1;
            const bool c = bits::popcount32((uint32_t)(reg & 0xFFFF) ^ wisun::kSfdCoded) <= 1;
            if (!u && !c) continue;
            // how well the 32 bits up to here fit: the soft distance from the slicing level
            double score = 0;
            for (int k = 0; k < 32; k++) score += std::fabs(at(g, t - k * sps) - m);
            if (d.qFound < 0) d.qFound = d.q;
            if (score > d.bestScore) { d.bestScore = score; d.bestT = t; d.coded = c && !u; }
        }
    }

    void search(Chan& c) {
        bool all = true;
        for (Demod& d : c.dem) {
            if (d.over) continue;
            extend(d, c.zr, c.zi, SIZE_MAX);
            if (!findStart(d)) { all = all && d.over; continue; }
            if (d.coded) { tel.fecFrames++; c.st = Busy; return; }
            // The low-pass is only about as wide as the signal, so a carrier off the channel's centre loses one tone's skirt: take the offset from
            // the preamble, mix it out and read the burst again through the centred filter
            double off = 0;
            for (int k = 16; k < 32; k++) off += at(d.g, d.bestT - k * d.r->sps);
            off /= 16 * d.r->decim;       // radians per channel sample
            const double hz = off * outRate / (2 * kPi);
            if (std::fabs(hz) > 0.5 * c.apart) { d.over = true; continue; }   // the neighbour channel's frame
            const double back = std::max(0.0, d.bestT - 60 * d.r->sps);
            Demod e = demod(d.r, (size_t)back * (size_t)d.r->decim);
            e.shiftHz = hz;
            c.dem.assign(1, std::move(e));
            c.st = Read; c.need = 0; c.tSfd = -1;
            return;
        }
        if (all) c.st = Busy;
    }
    // Up to kChase of the least reliable bits flipped: the combination whose CRC syndrome cancels the frame's (the CRC is linear, so the
    // syndrome of a set of flips is the sum of each flip's). With 2^14 candidates against a 32-bit CRC a wrong frame passes once in 260000.
    static constexpr int kChase = 14;
    static uint32_t check32(const std::vector<uint8_t>& p) {
        const size_t n = p.size();
        return wisun::crc32(p.data(), n - 4) ^ ((uint32_t)p[n - 4] | (uint32_t)p[n - 3] << 8 | (uint32_t)p[n - 2] << 16 | (uint32_t)p[n - 1] << 24);
    }
    static bool chase(std::vector<uint8_t>& p, const std::vector<float>& rel) {
        if (p.size() < 5) return false;
        const uint32_t s0 = check32(p);
        std::vector<int> idx(rel.size());
        for (size_t i = 0; i < idx.size(); i++) idx[i] = (int)i;
        const int k = std::min<int>(kChase, (int)idx.size());
        std::partial_sort(idx.begin(), idx.begin() + k, idx.end(), [&](int a, int b) { return rel[(size_t)a] < rel[(size_t)b]; });
        uint32_t e[kChase];
        for (int j = 0; j < k; j++) {
            const int q = idx[(size_t)j];
            p[(size_t)(q >> 3)] ^= (uint8_t)(1u << (q & 7));
            e[j] = check32(p) ^ s0;
            p[(size_t)(q >> 3)] ^= (uint8_t)(1u << (q & 7));
        }
        uint32_t acc = s0, mask = 0;
        for (uint32_t gc = 1; gc < (1u << k); gc++) {
            const int j = __builtin_ctz(gc);
            acc ^= e[j]; mask ^= 1u << j;
            if (acc == 0) {
                for (int i = 0; i < k; i++) if (mask >> i & 1) { const int q = idx[(size_t)i]; p[(size_t)(q >> 3)] ^= (uint8_t)(1u << (q & 7)); }
                return true;
            }
        }
        return false;
    }

    // The frame whose start search() found, as far as the channel's samples go: st stays Read until c.need of them are there, then Idle (a frame) or Busy
    void readFrame(Chan& c, bool last) {
        Demod& d = c.dem[0];
        // the samples from the search's start on with the offset mixed out
        std::vector<float> zr(c.zr.begin(), c.zr.end()), zi(c.zi.begin(), c.zi.end());
        turn(zr.data(), zi.data(), zr.size(), d.shiftHz / outRate, 0);
        d = [&] { Demod e = demod(d.r, d.from); e.shiftHz = d.shiftHz; return e; }();
        extend(d, zr, zi, SIZE_MAX);
        const std::vector<float>& g = d.g;
        const double sps = d.r->sps;
        const int D = d.r->decim;
        const size_t have = zr.size() - kPadZ;
        // the outputs up to t as channel samples; false: they are not all there yet
        auto enough = [&](double t) { if ((size_t)t + 1 <= g.size() || last) return true; c.need = std::max(have + 1, d.from + ((size_t)t + 1) * (size_t)D + 8); return false; };
        if (!findStart(d) || d.coded) { if (d.over || d.coded || last) c.st = Busy; else c.need = have + 1; return; }
        const double tSfd = d.bestT;
        // the carrier offset and the deviation from the 16 preamble bits and the delimiter
        double off = 0;
        for (int k = 16; k < 32; k++) off += at(g, tSfd - k * sps);
        off /= 16;
        double dev = 0;
        for (int k = 0; k < 32; k++) dev += std::fabs(at(g, tSfd - k * sps) - off);
        dev /= 32;
        c.st = Busy;
        if (dev <= 1e-6) return;
        c.st = Read;
        if (!enough(tSfd + 20 * sps)) return;
        double t = tSfd;
        int prev = wisun::kSfdUncoded & 1;   // the delimiter's last bit
        double err2 = 0; int nerr = 0;
        float lastRel = 0;
        auto readBit = [&]() {
            t += sps;
            const float s = (float)(at(g, t) - off);
            const int bit = s > 0;
            if (bit != prev) {   // a transition: the sample half a bit earlier should sit on the slicing level
                const double mid = (at(g, t - sps / 2) - off) / dev;
                const double e = std::clamp(mid, -1.0, 1.0) * (bit ? 1 : -1);
                t -= 0.12 * e * sps / 2;
            }
            const double r = std::fabs(s) - dev;
            err2 += r * r; nerr++;
            off += 0.01 * (s - (bit ? dev : -dev));
            dev += 0.01 * (std::fabs(s) - dev);
            prev = bit;
            lastRel = (float)(std::fabs(s) / dev);
            return bit;
        };
        uint16_t phrBits = 0;
        for (int k = 0; k < 16; k++) phrBits = (uint16_t)(phrBits << 1 | readBit());
        const wisun::Phr phr = wisun::parsePhr(phrBits);
        const size_t fcsLen = phr.fcs2 ? 2 : 4;
        // A mode switch (the next frame comes in another PHY: FAN 1.1 OFDM or a faster FSK) or a PHR whose first bit was received wrong: read
        // as an ordinary frame first, counted as a mode switch only when that fails
        auto noFrame = [&] { if (phr.modeSwitch) modeSwitch(phrBits); c.st = Busy; };
        if (phr.length < (int)fcsLen + 3) { noFrame(); return; }
        if (!enough(t + (phr.length * 8 + 4) * sps)) return;
        if ((size_t)(t + (phr.length * 8 + 1) * sps) >= g.size() + 1) { noFrame(); return; }   // the burst ends before the frame
        std::vector<uint8_t> psdu((size_t)phr.length, 0);
        std::vector<float> rel((size_t)phr.length * 8);
        for (int k = 0; k < phr.length * 8; k++) { psdu[(size_t)(k >> 3)] |= (uint8_t)(readBit() << (k & 7)); rel[(size_t)k] = lastRel; }
        if (phr.whitened) wisun::whiten(psdu.data(), psdu.size());
        if (!wisun::fcsOk(psdu.data(), psdu.size(), phr.fcs2)) {
            if (phr.fcs2 || !chase(psdu, rel)) {
                if (!phr.modeSwitch) tel.blocksBad++;
                noFrame();
                return;
            }
            tel.corrected++;
        }
        // the frame is good: level over the frame, SNR from the slicer (positions in channel samples)
        const double i0 = (double)d.from + (tSfd - 48 * sps) * D, i1 = (double)d.from + t * D;
        double pw2 = 0; int np = 0;
        for (size_t i = (size_t)std::max(0.0, i0); i < (size_t)i1 && i < have; i++) { pw2 += (double)c.zr[kPadZ + i] * c.zr[kPadZ + i] + (double)c.zi[kPadZ + i] * c.zi[kPadZ + i]; np++; }
        Out o;
        o.rssi = (float)(10 * std::log10(pw2 / std::max(1, np) + 1e-20));
        o.snr = (float)(nerr && err2 > 0 ? 10 * std::log10(dev * dev / (err2 / nerr)) : 40);
        o.cfo = off * outRate / D / (2 * kPi) + d.shiftHz;
        o.sec = ((double)c.start + i0 * D1) / rate;
        // the next burst of this channel starts after this frame
        c.st = Idle; c.need = (size_t)i1;
        c.notBefore = (c.start + (int64_t)i1 * D1) / H;
        // (without its FCS: the CRC-32 over a frame and its own FCS is the same for every good frame)
        const uint32_t crc = wisun::crc32(psdu.data(), psdu.size() - fcsLen);
        for (const Recent& r : recent) if (r.crc == crc && std::fabs(r.sec - o.sec) < 0.003) return;   // already decoded
        recent.push_back({o.sec, crc});
        if (recent.size() > 64) recent.erase(recent.begin());
        o.psdu = std::move(psdu); o.fcs2 = phr.fcs2; o.br = d.r->br;
        take(o, c);
    }
    // The end of a recording: the frames that are complete in what is there (the detector stays where it is)
    void finish() {
        for (Chan& c : chans) if (c.st == Search || c.st == Read) { read(c, xBase + (int64_t)xHave, false, true); }
    }

    // ---------------------------------------------------------------- tables

    void reindex() {
        panIdx.clear(); nodeIdx.clear(); linkIdx.clear();
        for (size_t i = 0; i < tel.pans.size(); i++) panIdx[tel.pans[i].pan] = i;
        for (size_t i = 0; i < tel.nodes.size(); i++) nodeIdx[tel.nodes[i].euiNum] = i;
        for (size_t i = 0; i < tel.links.size(); i++) linkIdx[{tel.links[i].srcNum, tel.links[i].dstNum}] = i;
    }

    WsPan& panEntry(uint16_t pan) {
        auto it = panIdx.find(pan);
        if (it != panIdx.end()) return tel.pans[it->second];
        if (tel.pans.size() >= kWsPanMax) {
            size_t old = 0;
            for (size_t i = 1; i < tel.pans.size(); i++) if (tel.pans[i].lastSec < tel.pans[old].lastSec) old = i;
            tel.pans.erase(tel.pans.begin() + (ptrdiff_t)old);
            reindex();
        }
        WsPan p;
        p.pan = pan;
        p.firstSec = sigSec();
        tel.pans.push_back(std::move(p));
        panIdx[pan] = tel.pans.size() - 1;
        if (log && tel.pans.size() <= 20) { char b[80]; snprintf(b, sizeof b, "Wi-SUN: new PAN 0x%04X", pan); log(b); }
        return tel.pans.back();
    }

    WsNode& node(uint64_t eui) {
        auto it = nodeIdx.find(eui);
        if (it != nodeIdx.end()) return tel.nodes[it->second];
        if (tel.nodes.size() >= kWsNodeMax) {
            size_t old = 0;
            for (size_t i = 1; i < tel.nodes.size(); i++) if (tel.nodes[i].lastSec < tel.nodes[old].lastSec) old = i;
            tel.nodes.erase(tel.nodes.begin() + (ptrdiff_t)old);
            reindex();
        }
        WsNode n;
        n.euiNum = eui; n.eui = wisun::euiText(eui); n.vendor = zigbee::vendorOfExt(eui);
        n.firstSec = sigSec();
        n.channels.assign(allMhz.size(), 0);
        tel.nodes.push_back(std::move(n));
        nodeIdx[eui] = tel.nodes.size() - 1;
        return tel.nodes.back();
    }

    WsLink& link(uint64_t a, uint64_t b) {
        auto it = linkIdx.find({a, b});
        if (it != linkIdx.end()) return tel.links[it->second];
        if (tel.links.size() >= kWsLinkMax) {
            size_t old = 0;
            for (size_t i = 1; i < tel.links.size(); i++) if (tel.links[i].lastSec < tel.links[old].lastSec) old = i;
            tel.links.erase(tel.links.begin() + (ptrdiff_t)old);
            reindex();
        }
        WsLink l;
        l.srcNum = a; l.dstNum = b; l.src = wisun::euiText(a); l.dst = wisun::euiText(b);
        tel.links.push_back(std::move(l));
        linkIdx[{a, b}] = tel.links.size() - 1;
        return tel.links.back();
    }

    static void setRole(WsNode& n, const char* role) {
        static const char* const order[] = {"node", "LFN", "joining", "router", "border router"};
        auto rank = [](const std::string& r) { for (int i = 0; i < 5; i++) if (r == order[i]) return i; return -1; };
        if (rank(role) > rank(n.role)) n.role = role;
    }

    static std::string modesText(const std::vector<int>& m) {
        std::string s;
        char b[8];
        for (int v : m) { snprintf(b, sizeof b, "%s%d", s.empty() ? "" : " ", v); s += b; }
        return s;
    }

    void accept(const std::vector<uint8_t>& psdu, bool fcs2, const Chan& ch, int br, float rssi, float snr, double sec) {
        if (wire::on(wire::WiSun) && psdu.size() > (fcs2 ? 2u : 4u)) wire::Hub::get().publish(wire::WiSun, psdu.data(), psdu.size() - (fcs2 ? 2 : 4));   // as received, without the FCS (2 or 4 bytes, so the link type without FCS)
        using namespace wisun;
        const Frame f = parse(psdu.data(), psdu.size() - (fcs2 ? 2 : 4));
        tel.blocksOk++;
        lastGood = sigSec();
        ppsAcc++;
        if (f.utt >= 0 && f.utt < kWsUttTypes) tel.perUtt[f.utt]++;
        else tel.plain++;
        if (f.encrypted) tel.encryptedFrames++;
        std::string decryptedNote;
        if (f.encrypted) {
            voicekeys::CallKeyInfo ki; ki.protocol = voicekeys::Protocol::WiSun;
            for (const auto& k : voicekeys::KeyStore::instance().candidates(ki)) {
                std::vector<uint8_t> pl;
                if (k.key.size() == 16 && decryptFrame(psdu.data(), psdu.size() - (fcs2 ? 2 : 4), f, k.key.data(), pl)) { char b[40]; snprintf(b, sizeof b, " [decrypted, %zu bytes]", pl.size()); decryptedNote = b; break; }
            }
        }
        if (ch.grid >= 0 && (size_t)ch.grid < tel.perChannel.size()) tel.perChannel[(size_t)ch.grid]++;
        const int64_t wall = (int64_t)time(nullptr);
        // the channel number in the plan of the frame's bit rate
        int chNum = -1, opClass = 0;
        for (const auto& p : plansOf(region)) {
            if (p.rates[0].bitRate != br && p.rates[1].bitRate != br) continue;
            const int c = channelOf(p, ch.mhz);
            if (c >= 0 && std::fabs(channelMhz(p, c) - ch.mhz) < 1e-6) { chNum = c; opClass = p.opClass; break; }
        }
        int pan = -1;
        if (f.hasSrcPan && f.srcPan != 0xFFFF) pan = f.srcPan;
        else if (f.hasDestPan && f.destPan != 0xFFFF) pan = f.destPan;
        // the log
        WsFrame lf;
        lf.wallTime = wall; lf.sec = sec; lf.mhz = ch.mhz; lf.channel = chNum; lf.opClass = opClass; lf.bitRate = br;
        lf.utt = f.utt; lf.type = f.utt >= 0 ? uttName(f.utt) : frameTypeName(f.type);
        lf.src = srcText(f); lf.dst = dstText(f); lf.pan = pan; lf.len = (int)psdu.size();
        lf.rssi = rssi; lf.snrDb = snr; lf.encrypted = f.encrypted && decryptedNote.empty(); lf.ies = f.ies; lf.info = f.info + decryptedNote;
        static const char kHex[] = "0123456789abcdef";
        for (size_t i = 0; i + (fcs2 ? 2 : 4) < psdu.size(); i++) { lf.hex += kHex[psdu[i] >> 4]; lf.hex += kHex[psdu[i] & 15]; }
        tel.log.insert(tel.log.begin(), std::move(lf));
        if (tel.log.size() > kWsLogMax) tel.log.pop_back();
        WsHop hp;
        hp.sec = sec; hp.mhz = (float)ch.mhz; hp.utt = f.utt; hp.node = f.srcMode == 3 ? colourOf(f.srcExt) : -1;
        tel.hops.push_back(hp);
        if (tel.hops.size() > kWsHopMax) tel.hops.erase(tel.hops.begin(), tel.hops.begin() + (ptrdiff_t)(tel.hops.size() - kWsHopMax));
        if (!f.ok) return;
        // the network
        if (pan >= 0) {
            WsPan& p = panEntry((uint16_t)pan);
            p.packets++; p.rssi = rssi; p.lastSec = sigSec(); p.lastWall = wall;
            if (f.hasNetName) p.netName = f.netName;
            if (f.panVersion >= 0) p.panVersion = f.panVersion;
            if (f.hasPanIe) {
                p.panSize = f.panSize; p.tpsVersion = f.tpsVersion;
                if (f.routingCost == 0 && f.panSize > 0 && f.srcMode == 3) p.borderRouter = euiText(f.srcExt);
            }
            if (f.us.present && (f.utt == PA || p.unicast.empty())) p.unicast = scheduleText(f.us);
            if (f.bs.present) p.broadcast = scheduleText(f.bs);
            if (!f.phyModes.empty()) p.phyModes = modesText(f.phyModes);
        }
        // the sender
        if (f.srcMode == 3) {
            WsNode& n = node(f.srcExt);
            n.packets++; n.rssi = rssi; n.snrDb = snr; n.lastSec = sigSec(); n.lastWall = wall; n.last = f.info;
            n.lastMhz = ch.mhz; n.bitRate = br;
            if (ch.grid >= 0 && (size_t)ch.grid < n.channels.size()) n.channels[(size_t)ch.grid] = 1;
            if (f.utt >= 0 && f.utt < kWsUttTypes) n.perUtt[f.utt]++;
            if (f.encrypted) { n.encrypted++; n.frameCounter = f.frameCounter; }
            if (pan >= 0) n.pan = pan;
            if (f.us.present) n.unicast = scheduleText(f.us);
            if (f.bs.present) n.broadcast = scheduleText(f.bs);
            if (!f.phyModes.empty()) n.phyModes = modesText(f.phyModes);
            if (f.hasPanIe) { n.routingCost = f.routingCost; n.tpsVersion = f.tpsVersion; }
            switch (f.utt) {
            // routing cost 0 marks the border router, but some networks advertise 0 (and PAN size 0) from every router: only with a PAN size
            case PA: setRole(n, f.hasPanIe && f.routingCost == 0 && f.panSize > 0 ? "border router" : "router"); break;
            case PC: setRole(n, "router"); break;
            case PAS: case PCS: setRole(n, "joining"); break;
            case LPAS: case LPCS: setRole(n, "LFN"); break;
            case LPA: case LPC: setRole(n, "router"); break;
            default: setRole(n, "node"); break;
            }
            if (f.utt == Eapol) {
                if (f.eaEui) n.authenticator = euiText(f.eaEui);
                if (n.role == "node") setRole(n, "joining");
                const size_t c = f.info.find(", EAP");
                n.eapState = c != std::string::npos ? f.info.substr(c + 2, f.info.find(',', c + 2) - (c + 2)) : "EAPOL";
            }
        }
        // links: unicast frames from the sender, acks back to it with the level the acker measured (RSL-IE)
        if (f.srcMode == 3 && f.destMode == 3) {
            const bool ack = f.utt == AckFrame || f.type == Ack;
            WsLink& l = ack ? link(f.destExt, f.srcExt) : link(f.srcExt, f.destExt);
            if (ack) { l.acks++; if (f.rslDbm > -999) l.rslDbm = f.rslDbm; }
            else { l.frames++; l.rssi = rssi; }
            l.lastSec = sigSec(); l.lastWall = wall;
            WsNode& peer = node(f.destExt);
            if (pan >= 0 && peer.pan < 0) peer.pan = pan;
            if (peer.role.empty()) peer.role = "node";
        }
    }

    void report() {
        tel.seq++;
        tel.timeSec = sigSec();
        tel.levelDb = nPower ? (float)(10 * std::log10(power / (double)nPower + 1e-20)) : -200.f;
        power = 0; nPower = 0;
        tel.snrDb = (float)snrAvg;
        tel.state = sigSec() - lastGood < 10 ? 1 : 0;
        tel.dataValid = tel.state >= 1;
        if (sigSec() > busyFrom) tel.loadPct = (float)(100 * busySec / (sigSec() - busyFrom));
        busySec = 0; busyFrom = sigSec();
        while ((double)nIn >= nextPps && rate > 0) {   // one value a second
            tel.pps = (float)ppsAcc;
            tel.ppsHist.push_back((float)ppsAcc);
            if (tel.ppsHist.size() > kWsPpsHist) tel.ppsHist.erase(tel.ppsHist.begin());
            ppsAcc = 0; nextPps += rate;
        }
        WisunTelemetry out = tel;
        std::stable_sort(out.pans.begin(), out.pans.end(), [](const WsPan& x, const WsPan& y) { return x.lastSec > y.lastSec; });
        std::stable_sort(out.nodes.begin(), out.nodes.end(), [](const WsNode& x, const WsNode& y) { return x.lastSec > y.lastSec; });
        std::stable_sort(out.links.begin(), out.links.end(), [](const WsLink& x, const WsLink& y) { return x.lastSec > y.lastSec; });
        for (WsPan& p : out.pans) {
            int n = 0;
            for (const WsNode& d : out.nodes) if (d.pan == p.pan) n++;
            p.nodes = n;
        }
        std::lock_guard<std::mutex> lk(mu);
        pub = std::move(out);
    }
};

WisunReceiver::WisunReceiver() : p_(std::make_unique<Impl>()) {}
WisunReceiver::~WisunReceiver() = default;

void WisunReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void WisunReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
void WisunReceiver::setCenterHz(double hz) { if (hz != p_->centerHz.exchange(hz)) p_->resetReq = true; }
void WisunReceiver::setDialHz(double hz) { if (hz != p_->dialHz.exchange(hz)) p_->resetReq = true; }
void WisunReceiver::setRegion(const std::string& r) { std::lock_guard<std::mutex> lk(p_->mu); if (r != p_->regionSet) { p_->regionSet = r; p_->resetReq = true; } }
bool WisunReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= wisunTuning().minSampleRate - 1; }
void WisunReceiver::reset() { p_->resetReq = true; }
void WisunReceiver::clearResults() {
    {
        std::lock_guard<std::mutex> lk(p_->mu);   // the report at once; the feed thread's lists (and counters) on its next block
        WisunTelemetry e;
        Impl::moveLists(p_->pub, e);
        p_->resLoad = false;
        p_->pub.seq++;
    }
    p_->clearReq = true;
}

void WisunReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    if (m.clearReq.exchange(false)) m.clearAll();
    m.takeRequests();
    if (m.rate < wisunTuning().minSampleRate - 1 || n == 0) {
        if (m.rate > 0) { m.nIn += (int64_t)n; if ((double)m.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); } }
        return;
    }
    const DenormalsOff ftz;
    const auto t0 = std::chrono::steady_clock::now();
    size_t i = 0;
    while (i < n) {
        // up to the next report
        const size_t k = std::min(n - i, (size_t)std::max(1.0, m.nextReport - (double)m.nIn));
        m.input(x + i, k);
        m.nIn += (int64_t)k; m.nPower += (int64_t)k;
        i += k;
        if ((double)m.nIn >= m.nextReport) {
            m.busySec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            m.nextReport += 0.25 * m.rate;
            m.report();
        }
    }
    m.busySec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

void WisunReceiver::flush() {
    Impl& m = *p_;
    if (m.rate <= 0) return;
    m.finish();
    m.report();
}

std::string WisunReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return results::pack(p_->pub.timeSec, p_->pub.pans, p_->pub.nodes, p_->pub.links, p_->pub.log, p_->pub.hops);
}
bool WisunReceiver::loadResults(const std::string& blob) {
    double t0 = 0;
    WisunTelemetry l;
    if (!results::unpack(blob, t0, l.pans, l.nodes, l.links, l.log, l.hops)) return false;
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl::shiftTimes(l, p_->pub.timeSec - t0);
    WisunTelemetry c = l;
    Impl::moveLists(p_->pub, c);
    Impl::moveLists(p_->loaded, l);
    p_->loadedAt = p_->pub.timeSec;
    p_->resLoad = true;
    p_->pub.seq++;
    return true;
}
bool WisunReceiver::telemetry(WisunTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
void WisunReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

ModeTuning wisunTuning() {
    ModeTuning t;
    t.stdMode = 86; t.id = "wisun"; t.name = "Wi-SUN FAN";
    t.minMhz = 470; t.maxMhz = 2484; t.defMhz = 921.5;  // the band plans run from 470 MHz (China) to 2.4 GHz; the middle of the ANZ band
    t.sampleRate = 20000000;                 // all of 915 - 928 MHz at once (the nodes hop over every channel)
    t.basebandHz = 0;
    t.bandwidthMhz = 18;
    t.minSampleRate = 2000000;               // a few channels at a time from slower radios
    t.tuneOffsetHz = 0;                      // the DC spike falls between the 200 kHz channels
    return t;
}

} // namespace dect2
