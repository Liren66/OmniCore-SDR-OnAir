// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/muse/muse_rx.h"
#include "dect2/audio/audioout.h"
#include "dect2/muse/muse_audio.h"
#include "dect2/muse/muse_dsp.h"
#include "dect2/muse/muse_picture.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <mutex>
#include <vector>

namespace dect2 {

ModeTuning museTuning() {
    ModeTuning t;
    t.stdMode = 910;
    t.id = "muse";
    t.name = "MUSE";
    t.minMhz = 50;
    t.maxMhz = 6000;
    t.defMhz = 1200.0;
    t.sampleRate = 32e6;
    t.basebandHz = 32e6;
    t.bandwidthMhz = 27;
    t.minSampleRate = 20e6;
    return t;
}

namespace {

constexpr int kRestLooks = 5;
constexpr double kFineTuneHz = 200e3;   // 12 of the 255 levels

// Decoded channels to interleaved stereo at 48 kHz. Mode A mixes channels 1+3 and 2+4 and goes from 32 to 48 kHz
// with a windowed sinc (three half-input-step positions per two input samples).
struct Player {
    static constexpr int kHalf = 12;
    std::vector<float> l, r;   // 32 kHz history
    size_t next = 0;           // next output sample; it lies at kHalf + next * 2 / 3 input samples

    void reset() { l.clear(); r.clear(); next = 0; }

    void run(int mode, const std::array<std::vector<int16_t>, 4>& in, std::vector<float>& out) {
        constexpr float k = 1.0f / 32768;
        if (mode == 2) {
            for (size_t i = 0; i < in[0].size(); i++) { out.push_back(in[0][i] * k); out.push_back(in[1][i] * k); }
            return;
        }
        for (size_t i = 0; i < in[0].size(); i++) {
            l.push_back(0.5f * k * (float)(in[0][i] + in[2][i]));
            r.push_back(0.5f * k * (float)(in[1][i] + in[3][i]));
        }
        for (;;) {
            const double t = kHalf + (double)next * 2 / 3;
            const size_t i = (size_t)t;
            if (i + kHalf >= l.size()) break;
            float a = 0, b = 0, sum = 0;
            for (int j = 1 - kHalf; j <= kHalf; j++) {
                const double u = (double)j - (t - (double)i);
                const double x = 3.14159265358979323846 * u;
                const float w = (float)((std::fabs(u) < 1e-9 ? 1.0 : std::sin(x) / x) * (0.5 + 0.5 * std::cos(x / kHalf)));
                a += w * l[i + j];
                b += w * r[i + j];
                sum += w;
            }
            out.push_back(a / sum);
            out.push_back(b / sum);
            next++;
        }
        const size_t groups = next / 3;   // three outputs use up two inputs
        l.erase(l.begin(), l.begin() + (long)(2 * groups));
        r.erase(r.begin(), r.begin() + (long)(2 * groups));
        next -= 3 * groups;
    }
};

} // namespace

struct MuseReceiver::Impl {
    std::atomic<double> rate{0}, offset{0}, deviation{muse::kDeviationHz};
    std::atomic<bool> restart{true}, muted{false}, silent{false};
    std::atomic<float> volume{0.5f};
    std::function<void(const std::string&)> log;
    std::function<void(const float*, size_t)> tap;

    // owned by feed()
    muse::FmDemod demod;
    muse::LineSync sync;
    muse::PictureDecoder picture;
    muse::SoundDecoder sound;
    Player player;
    std::unique_ptr<AudioOut> audio;
    std::vector<float> levels, frameCopy, stereo;
    std::vector<cf32> partial;         // less than kFrontStep samples
    int done = 0;                      // samples of the present block
    bool wasLocked = false;            // at its start
    int64_t rest = 0;                  // samples to let pass before the next look for a signal
    double tuned = 0;                  // the offset in use
    std::array<std::vector<int16_t>, 4> pcm;
    MuseTelemetry t;
    int lastState = 0;
    double sinceReport = 0;
    int64_t looked = 0;                // samples of the present look

    // shared with the readers
    std::mutex m;
    MuseTelemetry shared;
    std::shared_ptr<const AtvFrame> latest;
    uint64_t seq = 0, frameSeq = 0;

    void start() {
        const double fs = rate;
        tuned = offset;
        demod.configure(fs, deviation, tuned);
        sync.configure(fs);
        levels.resize(muse::kFrontBlock);
        partial.clear();
        done = 0;
        wasLocked = false;
        rest = 0;
        looked = 0;
        sync.onFrame = [this](const float* f) { onFrame(f); };
        sync.onLoss = [this] {
            picture.reset();
            sound.reset();
            player.reset();
            t.dataValid = t.levelsOk = t.pulseOk = false;
        };
        picture.reset();
        sound = muse::SoundDecoder();
        player.reset();
        if (audio) audio->flush();
        t = MuseTelemetry();
        t.inputRate = fs;
        {
            std::lock_guard<std::mutex> lock(m);
            latest.reset();
        }
        publish();
    }

    // A part of a block, and what to do at the end of it
    void work(const cf32* x, int n) {
        demod.run(x, done, n, levels.data());
        sync.feed(levels.data(), (size_t)n);
        done += n;
        if (done < muse::kFrontBlock) return;
        done = 0;
        sync.endBlock();
        looked = sync.locked() ? 0 : looked + muse::kFrontBlock;
        if (sync.searchedInVain()) {
            // No signal here. The next look comes after five times as long as this one took: at most 4 ms, a tenth of a picture.
            rest = kRestLooks * looked;
            looked = 0;
            demod.restart();
            sync.restart(rest);
        }
        count(muse::kFrontBlock, wasLocked != sync.locked());
        wasLocked = sync.locked();
    }

    void count(int64_t samples, bool changed) {
        sinceReport += (double)samples;
        if (changed || sinceReport >= rate * 0.1) publish();
    }

    void onFrame(const float* levelsIn) {
        frameCopy.assign(levelsIn, levelsIn + muse::kFrameSamples);
        const muse::FrameCheck check = muse::restoreLevels(frameCopy.data());
        const muse::Control ctl[2] = {muse::readControl(frameCopy.data(), 0), muse::readControl(frameCopy.data(), 1)};
        auto out = std::make_shared<AtvFrame>();
        out->width = muse::kPicW;
        out->height = muse::kPicH;
        out->fieldRate = 60;
        out->colour = true;
        out->field = 1;
        out->rgba.resize((size_t)muse::kPicW * muse::kPicH * 4);
        picture.decode(frameCopy.data(), ctl, out->rgba.data());

        t.frames++;
        t.levelsOk = check.levelsOk;
        t.pulseOk = check.pulseOk;
        t.dataValid = check.levelsOk && check.pulseOk;
        (t.dataValid ? t.blocksOk : t.blocksBad)++;
        t.fieldMotion = ctl[0].motion;

        for (auto& c : pcm) c.clear();
        sound.frame(frameCopy.data(), pcm);
        play();
        {
            std::lock_guard<std::mutex> lock(m);
            out->seq = ++frameSeq;
            latest = std::move(out);
        }
        publish();
    }

    void play() {
        const int mode = sound.mode();
        t.audioMode = mode;
        t.audioChannels = mode == 1 ? 4 : mode == 2 ? 2 : 0;
        t.audioRate = mode == 1 ? 32000 : mode == 2 ? 48000 : 0;
        t.audioErrors = sound.errors();
        if (!mode || pcm[0].empty()) return;
        stereo.clear();
        player.run(mode, pcm, stereo);
        const size_t n = stereo.size() / 2;
        if (!n) return;
        if (tap) tap(stereo.data(), n);
        if (silent) return;
        if (!audio) {
            audio = std::make_unique<AudioOut>();
            audio->start(48000);
            audio->setStartThreshold(9600);
        }
        audio->setVolume(volume);
        audio->setMuted(muted);
        audio->write(stereo.data(), (int)n);
    }

    void publish() {
        t.lines = sync.lines();
        t.missed = sync.missed();
        t.locks = sync.locks();
        t.reanchors = sync.reanchors();
        t.syncQuality = t.lines ? 1.0f - (float)t.missed / (float)t.lines : 0.0f;
        t.lineErrPpm = sync.periodErrorPpm();
        t.state = !sync.locked() ? 0 : t.dataValid ? 2 : 1;
        t.snrDb = t.state ? std::max(0.0f, 40 * t.syncQuality - 4 * (float)std::min<uint64_t>(10, t.blocksBad)) : 0.0f;
        {
            std::lock_guard<std::mutex> lock(m);
            t.seq = ++seq;
            shared = t;
        }
        sinceReport = 0;
        if (t.state != lastState && log)
            log(t.state == 2 ? "MUSE: locked" : t.state == 1 ? "MUSE: line sync found" : "MUSE: signal lost");
        lastState = t.state;
    }
};

MuseReceiver::MuseReceiver() : p_(std::make_unique<Impl>()) {}
MuseReceiver::~MuseReceiver() = default;

void MuseReceiver::configure(double inputRateHz) {
    p_->rate = inputRateHz;
    p_->restart = true;
}
void MuseReceiver::setSignalOffset(double hz) { if (std::isfinite(hz)) p_->offset = hz; }
void MuseReceiver::setDeviationHz(double hz) {
    if (!(hz > 0)) return;
    p_->deviation = hz;
    p_->restart = true;
}
bool MuseReceiver::ready() const { return p_->rate >= museTuning().minSampleRate - 1; }
void MuseReceiver::reset() { p_->restart = true; }
void MuseReceiver::setVolume(float v) { p_->volume = std::clamp(v, 0.0f, 1.0f); }
void MuseReceiver::setMuted(bool m) { p_->muted = m; }
void MuseReceiver::setSilent(bool s) { p_->silent = s; }
void MuseReceiver::setAudioTap(std::function<void(const float*, size_t)> tap) { p_->tap = std::move(tap); }
void MuseReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->log = std::move(cb); }

void MuseReceiver::feed(const cf32* x, size_t n) {
    Impl& I = *p_;
    if (!ready()) return;
    if (I.restart.exchange(false)) I.start();
    if (const double hz = I.offset; hz != I.tuned) {
        // fine tuning keeps the picture; a step to another place starts anew
        if (std::fabs(hz - I.tuned) <= kFineTuneHz) { I.tuned = hz; I.demod.setOffset(hz); }
        else I.start();
    }
    constexpr size_t kStep = (size_t)muse::kFrontStep;
    while (n) {
        if (I.rest > 0) {
            const size_t m = (size_t)std::min<int64_t>(I.rest, (int64_t)std::min<size_t>(n, 1 << 20));
            I.rest -= (int64_t)m;
            I.count((int64_t)m, false);
            x += m;
            n -= m;
            continue;
        }
        if (I.partial.empty() && n >= kStep) {
            const size_t m = std::min(n / kStep * kStep, (size_t)(muse::kFrontBlock - I.done));
            I.work(x, (int)m);
            x += m;
            n -= m;
            continue;
        }
        const size_t m = std::min(n, kStep - I.partial.size());
        I.partial.insert(I.partial.end(), x, x + m);
        x += m;
        n -= m;
        if (I.partial.size() == kStep) {
            I.work(I.partial.data(), (int)kStep);
            I.partial.clear();
        }
    }
}

bool MuseReceiver::telemetry(MuseTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lock(p_->m);
    if (p_->shared.seq <= lastSeq) return false;
    out = p_->shared;
    return true;
}

std::shared_ptr<const AtvFrame> MuseReceiver::frame(uint64_t& lastSeq) {
    std::lock_guard<std::mutex> lock(p_->m);
    if (!p_->latest || p_->latest->seq <= lastSeq) return nullptr;
    lastSeq = p_->latest->seq;
    return p_->latest;
}

} // namespace dect2
