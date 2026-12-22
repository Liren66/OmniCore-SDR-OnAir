// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "jni_voice.h"
#include "dect2/audio/audioout.h"
#include "dect2/codec/codec_registry.h"
#include "dect2/dsp/resampler.h"
#include "dect2/engine/engine.h"
#include "dect2/tetra/tetra_traffic.h"
#include "dect2/tetra/tetra_voice_codec.h"
#include <chrono>
#include <mutex>
#include <vector>

using namespace dect2;

namespace {

constexpr int kOutRate = 48000;
using Clock = std::chrono::steady_clock;

// Lives as long as the process: the receiver's decoder thread may still be calling the sink while the app goes away.
struct TetraOut {
    tetra::TetraVoiceSink sink;
    std::mutex mu;                // the receiver's thread (audio) and the control calls (stop)
    AudioOut out;
    RationalResampler rs;
    int rsRate = 0;
    // A capture's audio comes in one run: what starts from silence waits for the end of its capture, so the sound does not run dry (CaptureLeadIn)
    tetra::CaptureLeadIn lead{kOutRate, 2, TetraReceiver::kCaptureSec};
    Clock::time_point heldSince{};

    void release() {              // mu held
        if (!lead.holding()) return;
        std::vector<float> o;
        lead.captureEnd(o);
        out.write(o.data(), (int)(o.size() / 2));
    }
    void pcm(const int16_t* x, size_t n, int rate) {
        if (rate <= 0 || !n) return;
        std::lock_guard<std::mutex> lk(mu);
        if (rate != rsRate) { rsRate = rate; rs.configure(rate, kOutRate); }
        if (!out.running()) out.start(kOutRate);
        const bool idle = !out.playing() && out.bufferedFrames() == 0;
        if (idle && !lead.holding()) { rs.reset(); heldSince = Clock::now(); }
        std::vector<cf32> in(n), up;
        for (size_t i = 0; i < n; i++) in[i] = cf32(x[i] / 32768.f, 0.f);
        rs.process(in.data(), n, up);
        std::vector<float> st(up.size() * 2), o;
        for (size_t i = 0; i < up.size(); i++) st[2 * i] = st[2 * i + 1] = up[i].real();
        lead.push(st.data(), up.size(), idle, o);
        if (!o.empty()) out.write(o.data(), (int)(o.size() / 2));
        if (lead.holding() && Clock::now() - heldSince > std::chrono::seconds(1)) release();   // no capture end came
    }
};
TetraOut* gTetra = nullptr;

}  // namespace

void onair::voiceWire(Engine& e) {
    if (gTetra) return;
    gTetra = new TetraOut();
    gTetra->sink.setFrameDecoder(tetra::makeTrafficFrameDecoder());   // channel decoding; the speech codec is the user's plug-in
    gTetra->sink.setPcmOut([](const int16_t* x, size_t n, int rate) { gTetra->pcm(x, n, rate); });
    gTetra->sink.setCaptureEnd([] { std::lock_guard<std::mutex> lk(gTetra->mu); gTetra->release(); });
    e.tetra().setVoiceSink(&gTetra->sink);
    e.tetradmo().setVoiceSink(&gTetra->sink);
}

void onair::voiceCodecs(Engine& e) {
    if (gTetra && !gTetra->sink.hasCodec() && codec::pluginLoaded("tetra")) gTetra->sink.setCodec(codec::pluginVocoder("tetra"));
    static bool fusion = false;
    if (!fusion && codec::pluginLoaded("ysf")) {
        if (auto c = codec::pluginVocoder("ysf")) {
            e.fusion().setSpeechCodec(std::move(c));
            e.setFusionCodecFactory([] { return codec::pluginVocoder("ysf"); });
            fusion = true;
        }
    }
}

void onair::voiceStop() {
    if (!gTetra) return;
    std::lock_guard<std::mutex> lk(gTetra->mu);
    std::vector<float> drop;
    gTetra->lead.captureEnd(drop);
    gTetra->out.stop();
}
