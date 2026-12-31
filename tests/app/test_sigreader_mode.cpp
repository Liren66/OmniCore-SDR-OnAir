// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader: tuning and the wiring of the engine and the screens (reading itself: tests/sigreader).
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include "dect2/sigreader/sigreader_live.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static std::string readFile(const std::string& rel) {
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/" + rel);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
static bool has(const std::string& s, const char* t) { return s.find(t) != std::string::npos; }

int main() {
    const dect2::ModeTuning mt = dect2::sigReaderTuning();
    CHECK(mt.stdMode == 917 && mt.minMhz <= 0.01 && mt.maxMhz >= 6000, "tuning");
    CHECK(has(readFile("app/ui/mode_table.cpp"), "{915, \"Unknown signal reader\", 0,"), "mode row");
    CHECK(has(readFile("app/panels/modeui.cpp"), "case 915: return &kSigReaderUi;"), "panel hook");
    { const std::string a = readFile("app/app.h"); const size_t q = a.find("constexpr int kNumFamilies = "); CHECK(q != std::string::npos && atoi(a.c_str() + q + 29) >= 916, "kNumFamilies"); }
    CHECK(has(readFile("app/state/app_state.cpp"), "a.tune.bandwidthMhz = sigReaderWidthHz() / 1e6;"), "the chosen width reaches the engine");
    const std::string ui = readFile("app/sigreader/sigreader_ui.cpp");
    CHECK(has(ui, "tablew::headersRow()") && has(ui, "resexp::saveButton") && has(ui, "engine.sigReader().clearResults()"), "table, export, Clear");
    CHECK(has(ui, "for (size_t i = t.results.size(); i-- > 0;)") && !has(ui, "read.list"), "the list shows the saved results");
    CHECK(has(readFile("core/src/engine/engine.cpp"), "rxSr_.finish();"), "the reading is kept at the final stop");
    CHECK(has(readFile("tools/ui_shots.sh"), "\"m-sigreader|"), "screen shot");
    std::printf(fails ? "sigreader mode: %d FAILED\n" : "sigreader mode: all passed\n", fails);
    return fails ? 1 : 0;
}
