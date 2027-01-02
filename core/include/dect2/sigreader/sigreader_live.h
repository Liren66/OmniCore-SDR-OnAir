// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The unknown signal reader for the engine: the band the user tuned goes to the receiver, finished signals and frames go to a saved list.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/sigreader/sigreader_tel.h"
#include <memory>

namespace dect2 {

class SigReaderLive {
public:
    SigReaderLive();
    ~SigReaderLive();
    void configure(double inputRateHz);
    bool ready() const;
    void reset();                        // after a retune; the results stay
    void finish();                       // at the final stop, with feed() no longer running: the signal being read is kept
    void setSignalOffset(double hz);     // where the tuned frequency lies, from the samples' centre
    void setWidthHz(double hz);          // the bandwidth the user set: 100 Hz up to the sample rate
    void setTunedHz(double hz);          // a change of the tuned frequency starts over
    void feed(const cf32* x, size_t n);
    bool telemetry(SigReaderTelemetry& out, uint64_t lastSeq) const;
    void clearResults();
    std::string saveResults() const;
    bool loadResults(const std::string& blob);

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

ModeTuning sigReaderTuning();
// modeOpt[0]: which test signal (sigreader::gen::TestSignal::Which); snrDb: Es/N0
std::unique_ptr<ModeSynth> makeSigReaderSynth(const SynthConfig& cfg, double sampleRate);

}  // namespace dect2
