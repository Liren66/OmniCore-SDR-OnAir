// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A recording that stops right after a transmission: the receiver still waits for more of it, and the engine has to tell it that nothing more
// comes, or the last message of the recording is never shown. An ALE call in a file that ends with the call; real time, about 15 s.
#include "dect2/ale/ale_gen.h"
#include "dect2/ale/ale_rx.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/modes.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
#include "../common/test_util.h"

int main() {
    const ModeTuning mt = aleTuning();
    AleGenConfig g;
    g.rate = mt.sampleRate; g.snrDb = 30; g.leadSec = 0.3;
    AleGenCall call;
    call.kind = AleGenCall::Individual; call.scanWords = 2;
    g.calls = {call};
    AleGenerator gen(g);
    std::vector<cf32> x((size_t)(gen.durationSec() * g.rate));
    gen.generate(x.data(), x.size());
    float top = 1e-9f;
    for (const cf32& v : x) top = std::max({top, std::fabs(v.real()), std::fabs(v.imag())});
    std::vector<int8_t> b(2 * x.size());
    for (size_t i = 0; i < x.size(); i++) { b[2 * i] = (int8_t)std::lrintf(x[i].real() / top * 120); b[2 * i + 1] = (int8_t)std::lrintf(x[i].imag() / top * 120); }
    const std::string path = "recording_end.cs8";
    FILE* f = std::fopen(path.c_str(), "wb");
    CHECK(f && std::fwrite(b.data(), 1, b.size(), f) == b.size(), "the recording is written");
    if (f) std::fclose(f);

    Engine e;
    e.ale().setSilent(true);
    DeviceInfo dev;
    dev.kind = DeviceInfo::File; dev.name = "File";
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6; t.bandwidthMhz = mt.bandwidthMhz; t.sampleRate = g.rate;
    FileOptions fo;
    fo.path = path; fo.format = FileFormat::CS8; fo.sampleRate = g.rate; fo.centreHz = t.centerHz; fo.loop = false;
    e.setStandard(mt.stdMode);
    std::string found;
    if (e.start(dev, t, fo)) {
        RxTelemetry rx;
        uint64_t seq = 0;
        const auto t0 = std::chrono::steady_clock::now();
        while (found.empty() && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < gen.durationSec() + 20) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (!e.latestRx(rx, seq)) continue;
            seq = rx.seq;
            for (const auto& v : rx.ale.events) if (v.from == "LY2ABC") found = v.from + " to " + v.to;
        }
        printf("  %.1f s recording: %llu words, call: %s\n", gen.durationSec(), (unsigned long long)rx.ale.blocksOk, found.empty() ? "none" : found.c_str());
        e.stop();
    } else CHECK(false, "the engine starts");
    CHECK(found == "LY2ABC to OH2XYZ", "the call at the end of the recording is shown: \"%s\"", found.c_str());
    std::remove(path.c_str());
    return testSummary("recording_end");
}
