// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The signal identifier names a strong DRM station wherever the capture starts. A narrow OFDM signal goes up and down by itself: in about one capture
// of a hundred that was taken for bursts ("pulses", first guess VDES), and in a few the finder dropped the station for a faint piece beside it.
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/sig_ident.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const double rate = 2e6;
    const size_t want = (size_t)(0.75 * rate);
    SynthConfig cfg;
    auto s = makeModeSynth(12, cfg, rate);
    CHECK(s != nullptr, "no DRM test signal");
    if (!s) return testSummary("sigid drm");
    std::vector<cf32> x(want), skip;
    int right = 0;
    const int captures = 150;
    for (int k = 0; k < captures; k++) {
        s->generate(x.data(), want);
        for (cf32& v : x) v = cf32(std::round(v.real() * 127) / 127, std::round(v.imag() * 127) / 127);   // an 8-bit radio
        std::string name = "nothing found";
        for (const sigid::Region& r : sigid::findRegions(x.data(), want, rate)) {
            if (std::fabs(r.centreHz) > 30e3 || r.snrDb < 20) continue;
            sigid::Options o;
            o.rfHz = 15.2e6; o.loHz = r.loHz; o.hiHz = r.hiHz;
            const sigid::Result id = sigid::identify(x.data(), want, rate, o);
            name = id.cands.empty() ? "no name" : id.cands[0].modeId;
            break;
        }
        CHECK(name == "drm", "capture %d: %s, expected drm", k, name.c_str());
        right += name == "drm";
        skip.resize((size_t)(rate * 0.07 * (k % 5)) + 1);
        s->generate(skip.data(), skip.size());
    }
    printf("DRM named in %d of %d captures\n", right, captures);
    return testSummary("sigid drm");
}
