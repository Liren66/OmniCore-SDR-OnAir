// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MOBITEX through the engine (setStandard(912)): the synthetic source sends frames, the receiver reports through latestRx().
#include "dect2/mobitex/mobitex_rcv.h"
#include "dect2/mobitex/mobitex_tel.h"
#include "dect2/engine/engine.h"
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"
#include "../common/test_long.h"

// the receiver alone: frames found in 8 s of signal (one every 2 s), with the carrier off and a weak signal
static void direct(double cfo, double snr) {
    const double rate = 2000000;
    SynthConfig c;
    c.cfoHz = cfo; c.snrDb = snr;
    auto syn = makeMobitexSynth(c, rate);
    MobitexReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-mobitexTuning().tuneOffsetHz);
    std::vector<cf32> b(20000);
    for (size_t n = 0; n < (size_t)(8.2 * rate); n += b.size()) { syn->generate(b.data(), b.size()); rx.feed(b.data(), b.size()); }
    MobitexTelemetry t;
    rx.telemetry(t, 0);
    // one row a frame: the searchers of the eight symbol phases must not list it several times
    std::string at;
    for (const MobitexFrameRow& f : t.frames) { char s[48]; snprintf(s, sizeof s, " %.3f s (%d of %d)", f.timeSec, f.crcOk, f.blocks); at += s; }
    CHECK(t.frames.size() >= 4 && t.frames.size() <= 5, "carrier %.0f Hz, %.0f dB: %zu frames listed:%s", cfo, snr, t.frames.size(), at.c_str());
    CHECK(t.blocksOk == 2 * t.frames.size(), "carrier %.0f Hz, %.0f dB: %llu blocks good", cfo, snr, (unsigned long long)t.blocksOk);
}

int main() {
    for (double cfo : {0.0, 2000.0, -2000.0}) { direct(cfo, 60); direct(cfo, 15); }
    const ModeTuning mt = mobitexTuning();
    CHECK(mt.stdMode == 912 && modeTuning(912) && modeTuningById("mobitex") && modeTuningById("mobitex")->stdMode == 912, "tuning table");
    Engine e;
    DeviceInfo dev;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6;
    t.bandwidthMhz = mt.bandwidthMhz;
    t.sampleRate = 2000000;
    t.synth.mode = 912;
    t.synth.snrDb = 25;
    FileOptions fo;
    e.setStandard(912);
    CHECK(e.start(dev, t, fo), "engine start");
    CHECK(e.activeStandard() == 911, "active standard %d", e.activeStandard());
    RxTelemetry rx;
    uint64_t seq = 0;
    int reports = 0, wrong = 0;
    const auto t0 = std::chrono::steady_clock::now();
    auto passed = [&] { return reports > 5 && wrong == 0 && rx.mobitexTel.blocksOk >= 2 && !rx.mobitexTel.frames.empty() && e.droppedSamples() == 0; };
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 60.0) {
        if (e.latestRx(rx, seq)) { seq = rx.seq; reports++; if (rx.standard != 911) wrong++; }
        if (!testLong() && passed()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const MobitexTelemetry& p = rx.mobitexTel;
    printf("  %d reports: %s\n", reports, mobitexSummary(p).c_str());
    CHECK(reports > 5 && wrong == 0, "%d reports, %d wrong", reports, wrong);
    CHECK(p.blocksOk >= 2 && !p.frames.empty(), "%llu blocks ok, %zu frames", (unsigned long long)p.blocksOk, p.frames.size());
    CHECK(e.droppedSamples() == 0, "dropped %llu", (unsigned long long)e.droppedSamples());
    e.stop();
    return testSummary("mobitex engine");
}
