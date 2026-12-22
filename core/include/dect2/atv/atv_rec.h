// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Record" in Analog TV: saves the decoded picture and the sound, separately or together. The receiver offers every picture it publishes and every
// block of 48 kHz sound with the time of its own input clock; this class only queues them (the receiver thread never waits for the disk or the
// encoder) and a worker thread encodes: MPEG-2 video (patent-free, FFmpeg) and FLAC or WAV sound. One file is Matroska (.mkv) with both; separate
// files are a picture-only .mkv and a .flac / .wav. The picture is placed on the sound's clock by the receiver's timestamps, so they stay in step.
#pragma once
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {
struct AtvFrame;

struct AtvRecOptions {
    bool picture = true, sound = true;
    bool oneFile = true;         // picture and sound in one .mkv; false: a picture .mkv and a sound file
    bool flac = true;            // the sound as FLAC (lossless, half the size), false: WAV (16-bit PCM)
};

struct AtvRecStats {
    bool active = false;
    double seconds = 0;          // picture time written so far (sound time when there is no picture)
    uint64_t frames = 0;         // pictures written
    uint64_t bytes = 0;          // size of the files so far
    uint64_t dropped = 0;        // pictures lost because the encoder could not keep up
    std::vector<std::string> paths;   // the files of this recording
    std::string error;           // why it ended by itself
};

class AtvRecorder {
public:
    static AtvRecorder& instance();
    // base: the path without the extension ("…/onair_tv_atv_471.250MHz_20261017-101500"); the extensions follow the options.
    bool start(const std::string& base, const AtvRecOptions& o, std::string& err);
    void stop();                 // writes the files out and closes them (waits for the encoder to finish what is queued)
    bool active() const { return active_.load(std::memory_order_acquire); }
    AtvRecStats stats() const;
    // Called by AtvReceiver. tSec: the receiver's input clock (seconds of signal fed) when the picture was completed / at the end of the sound block.
    // Never block, never encode.
    static void offerFrame(const std::shared_ptr<const AtvFrame>& f, double tSec) { AtvRecorder& r = instance(); if (r.active()) r.pushFrame(f, tSec); }
    static void offerAudio(const float* left, const float* right, size_t n, double tSec) { AtvRecorder& r = instance(); if (r.active()) r.pushAudio(left, right, n, tSec); }
    static std::string baseName(const std::string& modeId, double freqHz);   // "onair_tv_atv_471.250MHz_20261017-101500"
    AtvRecorder();
    ~AtvRecorder();

private:
    void pushFrame(const std::shared_ptr<const AtvFrame>& f, double tSec);
    void pushAudio(const float* left, const float* right, size_t n, double tSec);
    struct Impl;
    std::unique_ptr<Impl> p_;
    std::atomic<bool> active_{false};
};

}  // namespace dect2
