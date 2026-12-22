// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #973 over the air: the TETRA test signal's scene 4 (a clear cell sending SDS text on its control channel) through the receiver. Every message
// must reach the message list as text: ISO 8859-2 and ISO 8859-5 over the SDS transport layer, a two-part concatenated text (user data header)
// and a three-part concatenated SDS in the 7-bit alphabet put back together. Run at 30, 15 and 10 dB SNR with a 1.5 kHz tuning error; the time
// each SNR needed is printed.
#include "dect2/tetra/tetra_gen.h"
#include "dect2/tetra/tetra_rx.h"
#include "dect2/tetra/tetra_tel.h"
#include "dect2/engine/modes.h"
#include "dect2/source/source.h"
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
using namespace dect2;
#include "../common/test_util.h"

namespace {
bool has(const TetraTelemetry& t, const char* text) {
    for (const auto& r : t.sds) if (r.kind == "text" && r.text == text) return true;
    return false;
}
int found(const TetraTelemetry& t) { int n = 0; for (const char* s : tetra::kTetraTestSdsText) n += has(t, s); return n; }
}  // namespace

int main() {
    const double rate = 300e3;
    for (double snr : {30.0, 15.0, 10.0}) {
        SynthConfig sc;
        sc.mode = 48; sc.snrDb = snr; sc.cfoHz = 1500; sc.modeOpt[0] = 4;
        auto syn = makeTetraSynth(sc, rate);
        TetraReceiver rx;
        rx.configure(rate);
        rx.setCenterHz(kTetraTestCentreHz);
        const size_t chunk = (size_t)(rate * 0.05);
        std::vector<cf32> buf(chunk);
        TetraTelemetry t;
        double sec = 0;
        while (sec < 30) {   // the nine PDUs go round every 2.3 s, a capture is 2.3 s
            syn->generate(buf.data(), chunk);
            rx.feed(buf.data(), chunk);
            while (rx.busy()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
            sec += 0.05;
            rx.telemetry(t, 0);
            if (found(t) == 4) break;
        }
        rx.feed(buf.data(), 1);
        rx.telemetry(t, 0);
        printf("SNR %.0f dB: %d of 4 messages as text after %.1f s of signal\n", snr, found(t), sec);
        for (const char* s : tetra::kTetraTestSdsText) CHECK(has(t, s), "SNR %.0f dB: message '%s' not in the list", snr, s);
        bool part = false;
        for (const auto& r : t.sds) part |= r.text.rfind("[part ", 0) == 0;
        CHECK(part, "SNR %.0f dB: the single parts are listed too", snr);
        if (fails) for (const auto& r : t.sds) printf("  heard: %s | %s\n", r.kind.c_str(), r.text.c_str());
    }
    return testSummary("test_tetra_sdsair");
}
