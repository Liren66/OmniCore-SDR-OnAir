// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader mode telemetry, shared by the engine and the UI. The first members are copied into RxTelemetry.
#pragma once
#include "dect2/sigreader/sigreader_rx.h"
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace dect2 {

// one line of the saved results: a signal that was read and has ended, or one frame
struct SigReaderResult {
    int64_t when = 0;            // wall clock, seconds since 1970
    double timeSec = 0;          // signal time since the receiver started: first heard (signal) or received (frame)
    double lengthSec = 0;        // signal only
    bool frame = false;
    std::string keying;          // "2-FSK", "QPSK" ... (sigreader::familyName)
    double symbolRate = 0, shiftHz = 0, carrierHz = 0;   // carrierHz from the tuned frequency
    std::string code;            // signal: the code of the text; frame: the check ("CRC-16")
    std::string text;            // signal: the text read, may be empty; frame: its bytes in hex
    int frames = 0, frameBits = 0;   // signal only: HDLC frames, length of the repeating frame (0 none)
};

struct SigReaderTelemetry {
    uint64_t seq = 0;
    int state = 0;               // 0 listening, 1 found (not yet measured or not readable), 2 reading
    double cfoHz = 0;            // Reading: the carrier from the tuned frequency
    float snrDb = 0;             // Reading only
    bool dataValid = false;      // Reading with a text, frames or a repeating frame
    uint64_t blocksOk = 0, blocksBad = 0;   // frames logged; never bad ones (only frames that pass their check are kept)

    double inputRate = 0, offsetHz = 0, widthHz = 0;   // the band given to the receiver: offset from the samples' centre, width
    sigreader::Telemetry read;   // the receiver's own view: points, bit rows, text, frames, why. Its list is not saved: use results
    std::vector<SigReaderResult> results;   // oldest first, at most kSigReaderResults
};

constexpr size_t kSigReaderResults = 500;

inline std::string sigReaderSummary(const SigReaderTelemetry& t) {
    if (t.state == 0) return "Unknown signal reader: listening";
    if (t.state == 1) return "Unknown signal reader: signal found";
    char b[160];
    snprintf(b, sizeof b, "Unknown signal reader: %s, %.0f Bd, SNR %.0f dB, %llu frames", sigreader::familyName(t.read.family), t.read.symbolRate, t.snrDb, (unsigned long long)t.blocksOk);
    return b;
}

}  // namespace dect2
