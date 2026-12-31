// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sigreader/sigreader_live.h"
#include "dect2/results/results_io.h"
#include "dect2/sigreader/sigreader_gen.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <mutex>

namespace dect2 {

namespace sr = sigreader;

struct SigReaderLive::Impl {
    sr::SigReaderRx rx;
    mutable std::mutex lock;             // pub, results, frames
    SigReaderTelemetry pub;              // under lock; pub.results stays empty, the list is below
    std::vector<SigReaderResult> results;
    uint64_t frameCount = 0;

    std::atomic<double> rate{0}, offset{0}, width{12500}, tuned{0};
    std::atomic<bool> restart{false}, wantClear{false};

    // feed thread only
    sr::Telemetry last;
    double setOffset = 0, setWidth = 0;
    double since = 0;                    // signal time when the reading began
    bool haveItem = false;
    sr::ReadItem lastItem;

    void add(SigReaderResult r) {        // under lock
        r.when = (int64_t)std::time(nullptr);
        results.push_back(std::move(r));
        if (results.size() > kSigReaderResults) results.erase(results.begin());
    }
    void addSignal(const sr::ReadItem& it) {
        SigReaderResult r;
        r.timeSec = it.timeSec; r.lengthSec = it.lengthSec; r.keying = sr::familyName(it.family);
        r.symbolRate = it.symbolRate; r.shiftHz = it.shiftHz; r.carrierHz = it.carrierHz;
        r.code = it.codeName; r.text = it.text; r.frames = it.frames; r.frameBits = it.frameBits;
        add(std::move(r));
    }
    // a restart makes the receiver drop what it is reading without listing it
    void keepReading() {
        if (last.state != sr::Telemetry::State::Reading) return;
        sr::ReadItem it;
        it.timeSec = since; it.lengthSec = std::max(0.0, last.timeSec - since);
        it.family = last.family; it.symbolRate = last.symbolRate; it.shiftHz = last.shiftHz; it.carrierHz = last.carrierHz;
        it.codeName = last.codeName; it.text = last.text.substr(0, 400);
        it.frames = (int)last.frames.size(); it.frameBits = last.frameBits;
        std::lock_guard<std::mutex> g(lock);
        addSignal(it);
        pub.seq++;
        last.state = sr::Telemetry::State::Listening; last.frames.clear();
    }

    void apply() {
        const double r = rate, o = offset, w = std::max(100.0, std::min<double>(width, r > 0 ? r : 1e12));
        if (o == setOffset && w == setWidth) return;
        keepReading();
        setOffset = o; setWidth = w;
        rx.setBand(o, w);
    }

    void take() {
        sr::Telemetry t;
        if (!rx.telemetry(t, last.seq)) return;
        const bool reading = t.state == sr::Telemetry::State::Reading;
        if (reading && last.state != sr::Telemetry::State::Reading) since = t.timeSec;
        std::lock_guard<std::mutex> g(lock);
        // the signals that ended since the last look: those after the last one seen
        size_t from = 0;
        if (haveItem) for (size_t k = t.list.size(); k-- > 0;) if (t.list[k].timeSec == lastItem.timeSec && t.list[k].lengthSec == lastItem.lengthSec && t.list[k].family == lastItem.family) { from = k + 1; break; }
        for (size_t k = from; k < t.list.size(); k++) addSignal(t.list[k]);
        haveItem = !t.list.empty();
        if (haveItem) lastItem = t.list.back();
        // the frames not seen before
        std::vector<char> used(last.frames.size(), 0);
        for (const sr::FrameRead& f : t.frames) {
            bool old = false;
            for (size_t k = 0; k < last.frames.size() && !old; k++)
                if (!used[k] && last.frames[k].timeSec == f.timeSec && last.frames[k].hex == f.hex) used[k] = old = true;
            if (old) continue;
            SigReaderResult r;
            r.frame = true; r.timeSec = f.timeSec; r.keying = sr::familyName(t.family);
            r.symbolRate = t.symbolRate; r.shiftHz = t.shiftHz; r.carrierHz = t.carrierHz;
            r.code = "CRC-" + std::to_string(f.checkBits); r.text = f.hex;
            add(std::move(r));
            frameCount++;
        }
        last = t;
        pub.seq++;
        pub.state = (int)t.state;
        pub.cfoHz = reading ? t.carrierHz : 0;
        pub.snrDb = reading ? (float)t.snrDb : 0.f;
        pub.dataValid = reading && (!t.text.empty() || !t.frames.empty() || t.frameBits > 0);
        pub.blocksOk = frameCount;
        pub.inputRate = rate; pub.offsetHz = setOffset; pub.widthHz = setWidth;
        pub.read = std::move(t);
    }
};

SigReaderLive::SigReaderLive() : p_(std::make_unique<Impl>()) {}
SigReaderLive::~SigReaderLive() = default;

void SigReaderLive::configure(double inputRateHz) {
    Impl& m = *p_;
    m.keepReading();
    m.rate = inputRateHz;
    m.restart = false;
    m.apply();
    m.rx.configure(inputRateHz);   // starts over and publishes
    m.take();
}
void SigReaderLive::finish() {
    Impl& m = *p_;
    m.keepReading();
}
bool SigReaderLive::ready() const { return p_->rate > 0; }
void SigReaderLive::reset() { p_->restart = true; }
void SigReaderLive::setSignalOffset(double hz) { p_->offset = hz; }
void SigReaderLive::setWidthHz(double hz) { if (hz > 0) p_->width = hz; }
void SigReaderLive::setTunedHz(double hz) {
    const double was = p_->tuned.exchange(hz);
    if (was > 0 && std::fabs(was - hz) > 0.5) p_->restart = true;
}

void SigReaderLive::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.rate <= 0) return;
    if (m.wantClear.exchange(false)) { m.rx.clearResults(); m.haveItem = false; }
    if (m.restart.exchange(false)) { m.keepReading(); m.rx.reset(); }
    m.apply();
    m.rx.push(x, n);
    m.take();
}

bool SigReaderLive::telemetry(SigReaderTelemetry& out, uint64_t lastSeq) const {
    std::lock_guard<std::mutex> g(p_->lock);
    if (p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    out.results = p_->results;
    return true;
}

void SigReaderLive::clearResults() {
    std::lock_guard<std::mutex> g(p_->lock);
    p_->results.clear();
    p_->frameCount = 0;
    p_->pub.blocksOk = 0;
    p_->pub.read.list.clear();
    p_->pub.seq++;
    p_->wantClear = true;
}

std::string SigReaderLive::saveResults() const {
    std::lock_guard<std::mutex> g(p_->lock);
    return p_->results.empty() ? std::string() : results::pack(p_->results);
}
bool SigReaderLive::loadResults(const std::string& blob) {
    std::lock_guard<std::mutex> g(p_->lock);
    if (!results::unpack(blob, p_->results)) return false;
    p_->pub.seq++;
    return true;
}

ModeTuning sigReaderTuning() {
    ModeTuning t;
    t.stdMode = 917;
    t.id = "sigreader";
    t.name = "Unknown signal reader";
    t.minMhz = 0.001; t.maxMhz = 6000; t.defMhz = 14.07;
    t.sampleRate = 2e6;
    t.bandwidthMhz = 0.0125;
    t.minSampleRate = 8000;
    t.tuneOffsetHz = 50000; t.offsetByRate = true; t.offsetByWidth = true;   // the tuned channel stays off the DC spike at any rate and width
    t.carrierAtCentre = true; t.notCircular = true;  // whatever it is pointed at
    return t;
}

namespace {

// The synthetic source: one of the reader's own test signals, scaled to leave headroom for its noise
class SigReaderSynth : public ModeSynth {
public:
    SigReaderSynth(const SynthConfig& cfg, double rate)
        : rate_(rate),
          snr_(std::max(-60.0, std::min(60.0, cfg.snrDb < -100 ? 60.0 : cfg.snrDb))),
          sig_((sr::gen::TestSignal::Which)std::max(0, std::min<int>(sr::gen::TestSignal::WhichCount - 1, cfg.modeOpt[0])), rate, cfg.cfoHz - sigReaderTuning().tuneOffsetHz, snr_),
          gain_((float)(0.2 / std::sqrt(1.0 + rate / sig_.rate() / std::pow(10.0, snr_ / 10)))) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        sig_.generate(out, n);
        for (size_t i = 0; i < n; i++) out[i] *= gain_;
    }

private:
    double rate_, snr_;
    sr::gen::TestSignal sig_;
    float gain_;
};

}  // namespace

std::unique_ptr<ModeSynth> makeSigReaderSynth(const SynthConfig& cfg, double sampleRate) {
    if (sampleRate < 8000 - 1) return nullptr;
    return std::make_unique<SigReaderSynth>(cfg, sampleRate);
}

}  // namespace dect2
