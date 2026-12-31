// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the live receiver: samples at any rate in; the user says roughly where the signal is (setBand). It finds the
// strongest signal's own band in there, measures it (sigreader_measure.h), demodulates it (sigreader_demod.h) and reads the bits (sigreader_bits.h). Everything runs inside push().
// A verdict counts once two measurements in a row agree. push() from one thread; setBand, reset, clearResults and telemetry from any.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/sigreader/sigreader_bits.h"
#include "dect2/sigreader/sigreader_measure.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::sigreader {

constexpr size_t kPicturePoints = 512, kShownBits = 2048, kListMax = 100, kFramesMax = 50;

struct FrameRead { double timeSec = 0; int checkBits = 16; std::string hex; };

// one signal that was read, for the list
struct ReadItem {
    double timeSec = 0, lengthSec = 0;   // first heard (from configure), and how long
    Family family = Family::Unknown;
    double symbolRate = 0, shiftHz = 0, carrierHz = 0;
    std::string codeName, text;          // empty when no text was read
    int frames = 0, frameBits = 0;       // HDLC frames, length of the repeating frame
};

struct Telemetry {
    enum class State : uint8_t { Listening, Found, Reading } state = State::Listening;
    uint64_t seq = 0;
    double timeSec = 0;                  // signal time since configure
    // where it looks (Found and Reading): the signal's own band inside setBand's, or all of it
    double bandOffsetHz = 0, bandWidthHz = 0;   // the offset from setBand's centre
    // of the signal being read (Reading)
    Family family = Family::Unknown;
    double confidence = 0, symbolRate = 0, shiftHz = 0, carrierHz = 0 /* from setBand's centre */, bandwidthHz = 0, snrDb = 0;
    double burstLengthSec = 0, burstPeriodSec = 0;
    double quality = 0;                  // 0..1: how close the symbols sit to their places
    std::string why;
    std::vector<cf32> points;            // at most kPicturePoints: PSK points, or levels in the real part
    bool levels = false;                 // points are levels (FSK, OOK)
    int frameBits = 0;                   // length of the repeating frame, 0: none found
    std::vector<std::string> bitRows;    // '0' / '1', at most kShownBits in all, rows of frameBits (else 64)
    std::string streamName;              // which way the symbols were turned into bits
    std::string text, codeName;          // the best text and its code
    double textScore = 0, textSure = 0;  // bits above chance (sigreader_bits.h); 0..1
    std::vector<FrameRead> frames;       // the last kFramesMax
    std::vector<ReadItem> list;          // read before, oldest first
};

class SigReaderRx {
public:
    SigReaderRx();
    ~SigReaderRx();
    void configure(double inputRateHz);
    void setBand(double centreHz, double widthHz);   // centre from the samples' centre; a change starts over (the list stays)
    void push(const cf32* x, size_t n);
    void feed(const cf32* x, size_t n) { push(x, n); }
    void reset();                                    // as after a retune; the list stays
    void clearResults();
    bool telemetry(Telemetry& out, uint64_t lastSeq) const;
    size_t memoryBytes() const;                      // of the buffers, for the test

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace dect2::sigreader
