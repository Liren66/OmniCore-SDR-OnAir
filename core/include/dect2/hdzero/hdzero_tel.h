// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero mode telemetry, shared by the receiver and the UI. The first members are copied into RxTelemetry (history plot, top bar).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/hdzero/hdzero_proto.h"
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace dect2 {

struct HdzeroTelemetry {
    uint64_t seq = 0;
    int state = 0;               // 0 searching, 1 the sample rate is too low for the signal found, 2 locked
    double cfoHz = 0;
    float snrDb = 0;             // MER of the data cells
    float levelDb = -200;        // dBFS of the capture
    bool dataValid = false;      // a picture has been decoded in the last second
    uint64_t blocksOk = 0;       // pictures received whole
    uint64_t blocksBad = 0;      // pictures with something missing

    double inputRate = 0, clockPpm = 0;
    bool narrow = false, swapped = false;
    std::string mode;            // "720p60", or "" while unknown
    int levelRatio = 2;
    uint64_t symbols = 0, lostSymbols = 0, badPackets = 0, pictures = 0, wholePictures = 0;
    uint64_t decoded = 0;        // pictures turned into video
    uint64_t dropped = 0;        // pictures thrown away because decoding was behind
    std::vector<cf32> constellation;
    bool haveStatus = false;
    hdzero::Status status;
    std::vector<hdzero::TextRow> text;   // the newest row of each number, by row
};

inline std::string hdzeroRowText(const hdzero::TextRow& r) {   // font characters that are not plain ASCII are shown as a middle dot
    std::string s;
    for (int c : r.chars) { if (c < 0 || c == 0) s += ' '; else if (c >= 32 && c < 127) s += (char)c; else s += "\xC2\xB7"; }
    while (!s.empty() && s.back() == ' ') s.pop_back();
    return s;
}

inline std::string hdzeroSummary(const HdzeroTelemetry& t) {
    char b[200];
    if (t.state == 1) return "HDZero: signal found, the sample rate is too low (wide needs 27 Msps, narrow 17 Msps)";
    if (t.state != 2) return "HDZero: searching";
    snprintf(b, sizeof b, "HDZero %s %s: MER %.1f dB, %llu pictures, %llu whole", t.mode.c_str(), t.narrow ? "narrow" : "wide", t.snrDb, (unsigned long long)t.pictures, (unsigned long long)t.wholePictures);
    return b;
}

} // namespace dect2
