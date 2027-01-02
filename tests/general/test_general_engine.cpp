// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// General receiver through the engine (setStandard(57)): the synthetic source plays an NFM station on the default frequency, the
// receiver reports through latestRx() with the squelch open. No sound.
#include "dect2/general/general_rx.h"
#include "dect2/engine/engine.h"
#include <chrono>
#include <cstdio>
#include <thread>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const ModeTuning mt = generalTuning();
    CHECK(mt.stdMode == 57 && modeTuningById("general") && modeTuningById("general")->stdMode == 57, "tuning table");
    Engine e;
    DeviceInfo dev;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6;
    t.bandwidthMhz = mt.bandwidthMhz;
    t.sampleRate = mt.sampleRate;
    t.synth.mode = 57;
    t.synth.snrDb = 25;
    FileOptions fo;
    e.general().setSilent(true);
    e.setStandard(57);
    CHECK(e.start(dev, t, fo), "engine start");
    CHECK(e.activeStandard() == 56, "active standard %d", e.activeStandard());
    RxTelemetry rx;
    uint64_t seq = 0;
    int reports = 0, wrong = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 3.0) {
        if (e.latestRx(rx, seq)) { seq = rx.seq; reports++; if (rx.standard != 56) wrong++; }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const GeneralTelemetry& g = rx.general;
    printf("  %d reports: %s\n", reports, generalSummary(g).c_str());
    CHECK(reports > 10 && wrong == 0, "%d reports, %d wrong", reports, wrong);
    CHECK(rx.rateOk, "rate");
    CHECK(g.squelchOpen && g.dataValid && g.snrDb > 15, "squelch %d snr %.1f", g.squelchOpen, g.snrDb);
    CHECK(e.droppedSamples() == 0, "dropped %llu", (unsigned long long)e.droppedSamples());
    e.stop();
    // #1114: the radio sits above the dial, but never so far that the channel leaves the middle of a slow capture
    CHECK(tuneOffsetAt(mt, 2e6) == mt.tuneOffsetHz && tuneOffsetAt(mt, 0) == mt.tuneOffsetHz, "2 Msps: the whole offset");
    for (double r : {48e3, 96e3, 192e3, 250e3, 500e3, 1e6}) CHECK(tuneOffsetAt(mt, r) > 0 && tuneOffsetAt(mt, r) <= r / 8 + 1, "offset at %.0f", r);
    for (double r : {1e6, 500e3, 250e3}) {
        t.sampleRate = r;
        CHECK(e.start(dev, t, fo), "start at %.0f", r);
        const double off = e.captureCentreHz() - t.centerHz;
        CHECK(off > 0 && off <= r / 8 + 1, "the marker is %.0f Hz from the centre at %.0f", off, r);
        bool heard = false;
        const auto t1 = std::chrono::steady_clock::now();
        while (!heard && std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count() < 4.0) {
            if (e.latestRx(rx, seq)) { seq = rx.seq; heard = rx.standard == 56 && rx.general.squelchOpen && rx.general.snrDb > 10; }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        CHECK(heard, "the station is received at %.0f (squelch %d, %.1f dB)", r, rx.general.squelchOpen, rx.general.snrDb);
        e.stop();
    }
    printf(fails ? "general engine: %d FAILED\n" : "general engine: all passed\n", fails);
    return fails ? 1 : 0;
}
