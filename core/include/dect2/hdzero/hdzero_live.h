// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero for the engine: IQ in; pictures, status and text out. feed() runs the receiver; the picture decoder has its own thread and drops pictures
// (counted) when it falls behind.
#pragma once
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/hdzero/hdzero_tel.h"
#include "dect2/tv/player.h"
#include <functional>
#include <memory>

namespace dect2 {

class HdzeroLive {
public:
    HdzeroLive();
    ~HdzeroLive();
    void configure(double inputRateHz);
    void reset();   // after a retune
    bool ready() const;   // false before configure() with a usable rate
    bool threadStarted() const;   // the picture thread starts with the first usable configure()
    void feed(const cf32* x, size_t n);
    bool telemetry(HdzeroTelemetry& out, uint64_t lastSeq);
    std::shared_ptr<const VideoFrame> frame(uint64_t& lastSeq);   // the newest picture
    void setLogCallback(std::function<void(const std::string&)> cb);   // locked / lost lines, at most one in 5 s of signal

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

ModeTuning hdzeroTuning();
std::unique_ptr<ModeSynth> makeHdzeroSynth(const SynthConfig& cfg, double sampleRate);

} // namespace dect2
