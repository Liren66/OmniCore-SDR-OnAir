// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Engine::stop() does not wait for work that was not started: neither for the pacing of the source nor for a source that is faster than the receiver.
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>
using namespace dect2;

static double stopMs(Engine& e, double pace, int playMs) {
    const ModeTuning* m = nullptr;
    for (int s = 8; s < 200 && !m; s++) if (const ModeTuning* t = modeTuning(s); t && std::string(t->id) == "dmr") m = t;
    if (!m) { printf("no DMR mode\n"); exit(1); }
    e.setStandard(m->stdMode);
    TuneSettings t;
    t.bandwidthMhz = m->bandwidthMhz; t.sampleRate = m->sampleRate; t.centerHz = m->defMhz * 1e6;
    t.synth.mode = m->stdMode; t.synth.pace = pace;
    DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "synthetic";
    if (!e.start(dev, t, FileOptions())) { printf("start failed: %s\n", e.startError().c_str()); exit(1); }
    std::this_thread::sleep_for(std::chrono::milliseconds(playMs));
    const auto a = std::chrono::steady_clock::now();
    e.stop();
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
}

int main() {
    Engine e;
    e.setComputeMode(0);
    int bad = 0;
    // a source at a ninetieth of real time sleeps more than 1 s between two blocks: stop() ends the sleep
    const double slow = stopMs(e, 0.011, 100);
    printf("slow source: stop() %.0f ms\n", slow);
    if (slow > 700) bad++;
    // a source that never waits for its time: the analysis thread has always more to read, and stopped only 250 ms after the start
#ifdef _WIN32
    _putenv_s("DECT2_NOPACE", "1");
#else
    setenv("DECT2_NOPACE", "1", 1);
#endif
    std::vector<double> ms;
    for (int i = 0; i < 9; i++) ms.push_back(stopMs(e, 1.0, 60));
    std::sort(ms.begin(), ms.end());
    printf("unpaced source: stop() median %.0f ms, worst %.0f ms\n", ms[4], ms.back());
    if (ms[4] > 100) bad++;
    printf(bad ? "FAIL\n" : "OK\n");
    return bad ? 1 : 0;
}
