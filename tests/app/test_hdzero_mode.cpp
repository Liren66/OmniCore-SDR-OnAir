// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero: the engine on the synthetic source locks and decodes pictures; tuning and engine wiring.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static std::string readFile(const std::string& rel) {
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/" + rel);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
static bool has(const std::string& s, const char* t) { return s.find(t) != std::string::npos; }

// the picture thread exists only once the mode is set up, and the log says locked and lost, at most once in 5 s of signal
static void threadAndLog() {
    using namespace dect2;
    { Engine e; CHECK(!e.hdzero().threadStarted(), "a new engine started the HDZero thread"); }
    constexpr double kFs = 18e6;   // enough for the narrow signal
    HdzeroLive live;
    live.configure(0);
    CHECK(!live.threadStarted() && !live.ready(), "a thread without a usable rate");
    std::vector<std::string> lines;
    live.setLogCallback([&](const std::string& s) { lines.push_back(s); });
    live.configure(kFs);
    CHECK(live.threadStarted() && live.ready(), "no picture thread after configure");
    SynthConfig c;
    c.snrDb = 25;
    auto synth = makeHdzeroSynth(c, kFs);
    std::vector<cf32> sig((size_t)(0.5 * kFs)), quiet(65536, cf32(0, 0));
    synth->generate(sig.data(), sig.size());
    live.feed(sig.data(), sig.size());
    CHECK(lines.size() == 1 && lines[0].find("540p") != std::string::npos, "%zu lines after the signal, first '%s'", lines.size(), lines.empty() ? "" : lines[0].c_str());
    auto feedQuiet = [&](double sec) { for (double n = 0; n < sec * kFs; n += (double)quiet.size()) live.feed(quiet.data(), quiet.size()); };
    feedQuiet(3);
    CHECK(lines.size() == 1, "a second line within 5 s (%zu)", lines.size());
    feedQuiet(2.5);
    CHECK(lines.size() == 2 && lines.back() == "HDZero: signal lost", "%zu lines, last '%s'", lines.size(), lines.empty() ? "" : lines.back().c_str());
}

static void engineRun() {
    using namespace dect2;
    const ModeTuning mt = hdzeroTuning();
    DeviceInfo dev;
    dev.kind = DeviceInfo::Synthetic;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6; t.bandwidthMhz = mt.bandwidthMhz; t.sampleRate = mt.sampleRate;
    t.synth.mode = mt.stdMode;
    Engine e;
    e.setStandard(mt.stdMode);
    CHECK(e.start(dev, t, FileOptions{}), "the engine did not start (%s)", e.startError().c_str());
    RxTelemetry r;
    uint64_t seq = 0, frameSeq = 0;
    int frames = 0, w = 0, h = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(40) && !(r.hdzero.state == 2 && r.hdzero.decoded >= 10 && frames > 0 && r.hdzero.haveStatus && !r.hdzero.text.empty())) {
        if (e.latestRx(r, seq)) seq = r.seq;
        if (auto f = e.hdzero().frame(frameSeq)) { frames++; w = f->w; h = f->h; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(e.hdzero().threadStarted(), "the engine in HDZero mode has no picture thread");
    e.stop();
    const HdzeroTelemetry& z = r.hdzero;
    CHECK(z.state == 2 && z.mode == "720p60" && !z.narrow, "state %d, mode '%s'", z.state, z.mode.c_str());
    CHECK(z.decoded >= 10 && frames > 0 && w == 960 && h == 720, "%llu pictures decoded, %d seen, %d x %d", (unsigned long long)z.decoded, frames, w, h);
    CHECK(z.haveStatus && z.status.controller == "TEST" && z.status.aspect == 169, "status packet");
    CHECK(z.text.size() == 2 && dect2::hdzeroRowText(z.text[0]).find("ONAIR") != std::string::npos, "%zu text rows", z.text.size());
    std::printf("hdzero engine: %s, MER %.1f dB, %llu decoded, %llu dropped, %llu of %llu whole\n", z.mode.c_str(), z.snrDb, (unsigned long long)z.decoded, (unsigned long long)z.dropped,
                (unsigned long long)z.wholePictures, (unsigned long long)z.pictures);
}

int main() {
    const dect2::ModeTuning mt = dect2::hdzeroTuning();
    CHECK(mt.stdMode == 916 && dect2::modeTuningById("hdzero") && dect2::modeTuningById("hdzero")->stdMode == 916 && dect2::modeTuning(916), "tuning table");
    CHECK(mt.minMhz <= 5362.0 && mt.maxMhz >= 5945.0, "band");
    CHECK(has(readFile("app/ui/mode_table.cpp"), "{914, \"HDZero (digital FPV)\", 0,"), "mode row");
    CHECK(has(readFile("app/panels/modeui.cpp"), "case 914: return &kHdzeroUi;"), "panel hook");
    CHECK(has(readFile("core/src/engine/engine_telemetry.cpp"), "case 915: return pollStd(rxHd_, 915, t, seqs[914]"), "telemetry case");
    const std::string modes = readFile("core/src/engine/modes.cpp");
    CHECK(has(modes, "hdzeroTuning()") && has(modes, "case 916: return makeHdzeroSynth") && has(modes, "case 915: return hdzeroSummary"), "modes.cpp wiring");
    const std::string eng = readFile("core/src/engine/engine.cpp");
    CHECK(has(eng, "if (a == 915) { rxHd_.feed(x, n); return; }") && has(eng, "case 915: f(rxHd_); break;"), "engine feed and reset");
    { const std::string a = readFile("app/app.h"); const size_t q = a.find("constexpr int kNumFamilies = "); CHECK(q != std::string::npos && atoi(a.c_str() + q + 29) >= 915, "kNumFamilies"); }
    { const std::string e = readFile("core/include/dect2/engine/engine.h"); const size_t q = e.find("kPollSeqSlots = "); CHECK(q != std::string::npos && atoi(e.c_str() + q + 16) >= 915, "kPollSeqSlots"); }
    CHECK(has(readFile("docs/MODE-NUMBERS.md"), "| HDZero (digital FPV video) | 914 | 916 | 915 | 914 |"), "numbers table");
    threadAndLog();
    engineRun();
    std::printf(fails ? "hdzero mode: %d FAILED\n" : "hdzero mode: all passed\n", fails);
    return fails ? 1 : 0;
}
