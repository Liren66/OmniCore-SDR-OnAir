// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Opening a recording as the IQ file source, with the rate, centre, sample format and mode its side-car or its name gives (Recordings > Open).
#include "../app.h"
#include "dect2/engine/updater.h"
#include "dect2/source/iq_file.h"
#include "dect2/source/source.h"
#include <string>

namespace {

// The recording becomes the IQ file source, with the same settings the source's Open button sets. False (and the reason in the log) when
// the receiver runs or the file cannot be read.
bool openAsSource(App& a, const RecordingListing& r) {
    if (a.engine.running()) { a.engine.log("stop the receiver before opening a recording"); return false; }
    int fileIdx = -1;
    for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].kind == DeviceInfo::File) { fileIdx = i; break; }
    if (fileIdx < 0) { a.engine.log("no IQ file source in this build"); return false; }
    IqFileInfo info; std::string err;
    a.file.offsetBytes = 0; a.file.endBytes = 0; a.file.bigEndian = false; a.file.centreHz = 0;
    if (probeIqFile(r.path, info, err)) {   // a SigMF or WAV: its own rate, centre, sample format and start
        a.file.path = info.dataPath; a.file.format = info.format; a.file.bigEndian = info.bigEndian;
        a.file.offsetBytes = info.offsetBytes; a.file.endBytes = info.endBytes;
        if (info.sampleRate > 0) a.file.sampleRate = info.sampleRate;
        restoreRecordingMode(a, info.description, r.path);
        if (info.centerHz > 0) a.freqMhz = info.centerHz / 1e6;
    } else if (!err.empty()) { a.engine.log(err); return false; }
    else {   // a raw file without a sidecar: the rate and the format its name says
        a.file.path = r.path; a.file.format = guessFormat(r.path);
        const double g = guessSampleRate(r.path);
        if (g > 0) a.file.sampleRate = g;
    }
    a.devIdx = fileIdx;
    a.engine.log("IQ file: " + r.fileName);
    return true;
}

}  // namespace

// A recording by path as the IQ file source (the recordings manager's Open). A sample range (first < end) plays only that part: the file source
// starts at the first sample and stops at the end one.
bool recordingOpenPath(App& a, const std::string& path, uint64_t firstSample, uint64_t endSample) {
    RecordingListing r;
    r.path = path;
    const size_t sl = path.find_last_of("/\\");
    r.fileName = sl == std::string::npos ? path : path.substr(sl + 1);
    if (!openAsSource(a, r)) return false;
    if (endSample > firstSample) {
        const uint64_t bps = a.file.format == FileFormat::CF32 ? 8 : (a.file.format == FileFormat::CS8 || a.file.format == FileFormat::CU8) ? 2 : 4;
        const uint64_t base = a.file.offsetBytes;
        a.file.offsetBytes = base + firstSample * bps;
        a.file.endBytes = base + endSample * bps;
    }
    return true;
}
