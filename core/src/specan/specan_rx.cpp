// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Spectrum analyser receiver: wide sweeps put together from FFT snapshots, either from the HackRF's own sweep (blocks tagged with their
// tuning, through SaSweepTap) or by stepping the radio over the range. See specan_rx.h.
#include "dect2/specan/specan_rx.h"
#include "dect2/specan/specan_dsp.h"
#include "dect2/specan/specan_tel.h"
#include "dect2/specan/specan_res.h"
#include "specan_fft.h"
#include "specan_power.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <mutex>

namespace dect2 {

struct SpecanReceiver::Impl {
    std::mutex mu;                       // settings and telemetry
    double rate = 0, centre = 100e6;
    double lo = 1e6, hi = 6000e6, binHz = 1e5;
    double tuneLo = 0, tuneHi = 0;       // what the radio tunes to (0 = not known)
    int avgN = 8;
    bool spurs = true;
    bool dirty = true, peakReset = false;
    std::function<void(const std::string&)> logCb;
    std::function<bool(double)> retuneCb;
    double settleSec = -1;               // the radio's own settling after a retune (negative: not known)

    // the sweep (feed thread)
    SaStitcher st;
    SaPowerTraces tr;                    // under mu
    int nfft = 0;
    std::unique_ptr<SaPowerFft> fft;
    SaFloats pow;                        // the step's spectrum so far, in the transform's order
    std::vector<cf32> buf;               // the start of a transform's samples when a block ended inside it
    bool oneStep = false;                // the sweep is a single step (a file): the table map replaces the stitcher
    SaStepMap map;
    std::vector<double> oneLo;
    bool native = false;
    double lastLo = -1;
    std::vector<double> plan;            // stepped: the radio's centres
    size_t step = 0;
    size_t settle = 0, frames = 0;
    bool awaitFresh = false;             // retuned: the input is from the step before until inputFresh()
    std::atomic<bool> fresh{false};
    double stepLo = 0;
    std::chrono::steady_clock::time_point sweepT0 = std::chrono::steady_clock::now();
    float sweepMs = 0;
    uint64_t seq = 0, sweeps = 0, gaps = 0;
    size_t reach = 0;                    // grid bins the steps can cover (the rest is beyond what the radio tunes to)
    SpecanTelemetry tel;                 // its traces are made when it is read (render)
    bool haveTel = false, pending = false;   // pending: tr has a newer sweep than tel's traces

    static constexpr int kFrames = 4;    // FFTs averaged per step

    void log(const std::string& s) { if (logCb) logCb(s); }

    void setup(bool nat) {               // under mu
        if (pending) render();           // the last sweep of the old settings can still be read
        native = nat;
        const double r = native ? 20e6 : rate;
        if (r <= 0) return;
        const int n = saPickRes(binHz, rate, native).nfft;
        nfft = n;
        fft = std::make_unique<SaPowerFft>(n, native ? 1 : kFrames);
        pow.assign((size_t)n, 0.f);
        buf.reserve((size_t)n);
        double glo = lo, ghi = hi;
        if (!native && !retuneCb) { glo = centre - rate * 0.5; ghi = centre + rate * 0.5; }   // a file: the band it holds
        st.setGrid(saMakeGrid(glo, ghi, std::max(binHz, r / n)));
        tr.reset(st.grid().bins);
        tr.avgN = avgN;
        plan.clear();
        if (!native) {
            if (retuneCb) {
                double a = lo, b = hi;
                plan = saStepPlan(lo, hi, rate * 0.75, tuneLo, tuneHi, &a, &b);
                plan = saStepOrder(plan);   // fewer recalibrations of an AD9361 (the stitched result does not depend on the order)
                if (a > lo || b < hi) {
                    char m[200];
                    snprintf(m, sizeof m, "spectrum analyser: the radio tunes %.6g to %.6g MHz, so the sweep covers %.6g to %.6g MHz; the rest stays empty", tuneLo / 1e6, tuneHi / 1e6, a / 1e6, b / 1e6);
                    log(m);
                }
            } else plan.push_back(centre);
        }
        reach = st.grid().bins;
        if (!native && retuneCb) {   // the bins a step will cover (SaStitcher::add with usable = rate * 0.375)
            std::vector<char> on(st.grid().bins, 0);
            const SaGrid& g = st.grid();
            for (double c : plan)
                for (long k = std::max(0L, g.index(c - rate * 0.375)); k < (long)g.bins && k <= g.index(c + rate * 0.375); k++)
                    if (std::fabs(g.centre((size_t)k) - c) <= rate * 0.375) on[(size_t)k] = 1;
            reach = (size_t)std::count(on.begin(), on.end(), (char)1);
        }
        oneStep = !native && plan.size() == 1;
        if (oneStep) {
            oneLo = plan;
            map.build(st.grid(), plan[0], rate, (size_t)n, rate * 0.375, fft->order());
        }
        step = 0;
        startStep();
        st.beginSweep();
        lastLo = -1;
        sweepT0 = std::chrono::steady_clock::now();
        dirty = false;
    }

    void startStep() {
        frames = 0;
        buf.clear();
        if (native || plan.empty()) return;
        stepLo = plan[step];
        if (retuneCb && plan.size() > 1) { fresh = false; retuneCb(stepLo); awaitFresh = true; settle = settleSec >= 0 ? (size_t)(rate * settleSec) : (size_t)(rate * 0.004) + 32768; }   // the PLL and the samples on their way
        else settle = 0;
    }

    // One transform into the step's spectrum; addNow: it is the last of the step
    void spectrum(const cf32* x, double r, double loHz, bool addNow, double usable, double gap) {
        fft->add(x, pow.data(), frames == 0);
        frames++;
        if (!addNow) return;
        frames = 0;
        if (!oneStep) st.add(loHz, r, pow.data(), (size_t)nfft, usable, gap, fft->order());
    }

    void finishSweep() {
        const SaGrid& g = st.grid();
        const std::vector<double>& los = oneStep ? oneLo : st.stepLos();
        float* p = tr.next();
        if (oneStep) map.apply(pow.data(), p); else st.finishPower(p);
        const size_t cov = oneStep ? map.grid.size() : st.covered();
        const auto now = std::chrono::steady_clock::now();
        sweepMs = (float)std::chrono::duration<double, std::milli>(now - sweepT0).count();
        sweepT0 = now;
        sweeps++;
        if (cov < std::min(reach, g.bins)) gaps++;   // bins beyond what the radio tunes to are not a gap
        {
            std::lock_guard<std::mutex> lk(mu);
            if (spurs) saRemoveSpursPower(p, g.bins, g, los, std::max(g.binHz, 3 * (native ? 20e6 : rate) / nfft));
            tr.update();
            if (peakReset) { tr.resetPeak(); peakReset = false; }
            SpecanTelemetry& t = tel;
            t.seq = ++seq;
            t.state = 2;
            t.dataValid = true;
            t.blocksOk = sweeps; t.blocksBad = gaps;
            t.inputRate = rate;
            t.native = native;
            t.steps = (int)los.size();
            if (t.stepLos != los) t.stepLos = los;
            t.sweepMs = sweepMs;
            t.loHz = g.loHz; t.binHz = g.binHz;
            haveTel = pending = true;
        }
        if (!oneStep) st.beginSweep();
    }

    void render() {                      // under mu: the traces in dB and the strongest bin, for the report
        const size_t n = tr.bins();
        SpecanTelemetry& t = tel;
        t.live.resize(n); t.peak.resize(n); t.avg.resize(n);
        saPowerDb(tr.live(), t.live.data(), n);
        saPowerDb(tr.peak(), t.peak.data(), n);
        saPowerDb(tr.avg(), t.avg.data(), n);
        const size_t pk = (size_t)(std::max_element(tr.live(), tr.live() + n) - tr.live());
        t.levelDb = n ? t.live[pk] : -200;
        t.peakHz = t.loHz + ((double)pk + 0.5) * t.binHz;
        pending = false;
    }

    void feedNative() {
        std::vector<SaBlock> blocks;
        if (!SaSweepTap::get().take(blocks)) return;
        for (const auto& b : blocks) {
            if ((int)b.iq.size() < nfft) continue;
            if (lastLo >= 0 && b.loHz < lastLo - 1e6) finishSweep();
            lastLo = b.loHz;
            // hackrf_sweep's split: 2.5 .. 7.5 MHz either side of the LO at 20 Msps (no DC, no filter edges); the interleaved steps fill the rest
            spectrum(b.iq.data() + (b.iq.size() - (size_t)nfft), b.rateHz, b.loHz, true, b.rateHz * 0.375, b.rateHz * 0.125);
        }
    }

    void feedStepped(const cf32* x, size_t n) {
        if (awaitFresh && fresh.exchange(false)) awaitFresh = false;
        size_t i = 0;
        while (i < n) {
            if (awaitFresh) return;   // the rest of this block, and the blocks until inputFresh(), are from the step before
            if (settle) { const size_t d = std::min(settle, n - i); settle -= d; i += d; continue; }
            const cf32* at = x + i;      // straight from the block when it holds all of a transform's samples
            if (buf.empty() && n - i >= (size_t)nfft) i += (size_t)nfft;
            else {
                const size_t m = std::min((size_t)nfft - buf.size(), n - i);
                buf.insert(buf.end(), at, at + m);
                i += m;
                if (buf.size() < (size_t)nfft) break;
                at = buf.data();
            }
            const bool last = frames + 1 >= (size_t)kFrames;
            spectrum(at, rate, stepLo, last, rate * 0.375, 0);
            buf.clear();
            if (!last) continue;
            step++;
            if (step >= plan.size()) { step = 0; finishSweep(); }
            startStep();
        }
    }
};

SpecanReceiver::SpecanReceiver() : p_(std::make_unique<Impl>()) {}
SpecanReceiver::~SpecanReceiver() = default;

void SpecanReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rate = r; p_->dirty = true; p_->tel = SpecanTelemetry(); p_->haveTel = p_->pending = false; }
void SpecanReceiver::setCenterHz(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->centre) { p_->centre = hz; if (!p_->retuneCb) p_->dirty = true; } }
bool SpecanReceiver::ready() const { return p_->rate >= 1e6; }
void SpecanReceiver::reset() { std::lock_guard<std::mutex> lk(p_->mu); p_->dirty = true; }
void SpecanReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }
void SpecanReceiver::inputFresh() { p_->fresh = true; }
void SpecanReceiver::setRetuneCallback(std::function<bool(double)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->retuneCb = std::move(cb); p_->dirty = true; }
void SpecanReceiver::setRetuneSettle(double seconds) { std::lock_guard<std::mutex> lk(p_->mu); p_->settleSec = seconds; }
void SpecanReceiver::setRange(double lo, double hi) {
    if (hi < lo) std::swap(lo, hi);
    std::lock_guard<std::mutex> lk(p_->mu);
    if (lo != p_->lo || hi != p_->hi) { p_->lo = lo; p_->hi = std::max(hi, lo + 1e5); p_->dirty = true; }
}
void SpecanReceiver::setTuneRange(double lo, double hi) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (lo != p_->tuneLo || hi != p_->tuneHi) { p_->tuneLo = lo; p_->tuneHi = hi; p_->dirty = true; }
}
void SpecanReceiver::range(double& lo, double& hi) const { std::lock_guard<std::mutex> lk(p_->mu); lo = p_->lo; hi = p_->hi; }
void SpecanReceiver::setBinHz(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->binHz) { p_->binHz = std::max(100.0, hz); p_->dirty = true; } }
void SpecanReceiver::setAveraging(int n) { std::lock_guard<std::mutex> lk(p_->mu); p_->avgN = std::max(1, n); p_->tr.avgN = p_->avgN; }
void SpecanReceiver::setRemoveSpurs(bool on) { std::lock_guard<std::mutex> lk(p_->mu); p_->spurs = on; }
void SpecanReceiver::resetPeak() { std::lock_guard<std::mutex> lk(p_->mu); p_->peakReset = true; }

void SpecanReceiver::feed(const cf32* x, size_t n) {
    Impl& s = *p_;
    const bool nat = SaSweepTap::get().active();
    {
        std::lock_guard<std::mutex> lk(s.mu);
        if (s.dirty || nat != s.native) s.setup(nat);
    }
    if (!s.fft) return;
    if (s.native) s.feedNative(); else s.feedStepped(x, n);
}

bool SpecanReceiver::telemetry(SpecanTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->haveTel || p_->tel.seq == lastSeq) return false;   // nothing until the first sweep is done
    if (p_->pending) p_->render();
    out = p_->tel;
    return true;
}

ModeTuning specanTuning() {
    ModeTuning t;
    t.stdMode = 44; t.id = "specan"; t.name = "Spectrum analyser";
    t.minMhz = 1; t.maxMhz = 6000; t.defMhz = 100;
    t.sampleRate = 20e6;          // the HackRF's sweep runs at 20 Msps; other radios step at their own fastest rate
    t.basebandHz = 15e6;
    t.bandwidthMhz = 15;
    t.minSampleRate = 1e6;
    return t;
}

} // namespace dect2
