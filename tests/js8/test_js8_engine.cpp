// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// JS8Call through the engine (setStandard(39)): the synthetic source plays the test stations in step with the system clock, the
// receiver takes its slots from the same clock and reports through latestRx().
#include "dect2/js8/js8_rx.h"
#include "dect2/engine/engine.h"
#include <chrono>
#include <cstdio>
#include <thread>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const ModeTuning mt = js8Tuning();
    CHECK(mt.stdMode == 39 && modeTuningById("js8") && modeTuningById("js8")->stdMode == 39, "tuning table");
    {
        int n = 0; const Js8Preset* p = js8Presets(n); bool cb = false;
        for (int i = 0; i < n; i++) if (p[i].mhz == 27.245) cb = true;
        CHECK(cb, "11 m / CB band preset 27.245");
    }
    Engine e;
    DeviceInfo dev;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6;
    t.bandwidthMhz = mt.bandwidthMhz;
    t.sampleRate = mt.sampleRate;
    t.synth.mode = 39;
    t.synth.snrDb = 4;
    FileOptions fo;
    e.setStandard(39);
    CHECK(e.start(dev, t, fo), "engine start");
    CHECK(e.activeStandard() == 38, "active standard %d", e.activeStandard());
    RxTelemetry rx;
    uint64_t seq = 0;
    int reports = 0, wrong = 0;
    const auto t0 = std::chrono::steady_clock::now();
    // The slots follow the computer's clock: the turbo station sends every 12 s and the fast one every 20 s, so how many whole transmissions 26 s
    // hold depends on the second the test starts in (two or three, sometimes one). After 26 s it goes on until both were read, 60 s at most.
    auto secs = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    auto got = [&](const char* call) { int n = 0; for (const auto& d : rx.js8.decodes) n += d.from == call; return n; };
    while (secs() < 26.0 || (secs() < 60.0 && !(got("YL2XYZ") && got("ES1ABC")))) {
        if (e.latestRx(rx, seq)) { seq = rx.seq; reports++; if (rx.standard != 38) wrong++; }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const Js8Telemetry& j = rx.js8;
    int fastTurbo = 0;
    for (const auto& d : j.decodes) {
        printf("  %s %+5.1f dB %+5.2f s %6.0f Hz  %s\n", d.submode == 0 ? "N" : d.submode == 1 ? "F" : "T", d.snrDb, d.dt, d.hz, d.text.c_str());
        if (d.from == "YL2XYZ" || d.from == "ES1ABC") fastTurbo++;
    }
    printf("  %d reports: %s\n", reports, js8Summary(j).c_str());
    CHECK(reports > 20 && wrong == 0, "%d reports, %d wrong", reports, wrong);
    CHECK(rx.rateOk, "rate");
    CHECK(fastTurbo >= 2, "%d fast / turbo decodes", fastTurbo);
    CHECK(got("YL2XYZ") && got("ES1ABC"), "%d of the fast and %d of the turbo station in %.0f s", got("YL2XYZ"), got("ES1ABC"), secs());
    CHECK(!j.spectrum.empty(), "spectrum");
    CHECK(e.droppedSamples() == 0, "dropped %llu", (unsigned long long)e.droppedSamples());
    e.stop();
    printf(fails ? "js8 engine: %d FAILED\n" : "js8 engine: all passed\n", fails);
    return fails ? 1 : 0;
}
