// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel width DRM is given (nick, Discord, 5.4: "only 10 and 20 kHz, DRM+ no longer decodes"): DRM+ in the VHF bands is 100 kHz wide,
// and the engine places the offset tuning by the width. With 20 kHz at VHF the radio's DC spike sat 35 kHz from the centre, inside the
// DRM+ channel; with the DRM+ width it is outside, and the rate the offset asks for still carries the whole channel.
#include "dect2/drm/drm_rx.h"
#include "dect2/source/offset_tune.h"
#include <cstdio>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    CHECK(drmChannelMhz(9.5) == 0.02 && drmChannelMhz(26.0) == 0.02, "DRM30 below 30 MHz: 20 kHz");
    for (double f : {47.1, 87.6, 104.0, 174.1}) CHECK(drmChannelMhz(f) == 0.1, "DRM+ at %.1f MHz: 100 kHz", f);
    const ModeTuning t = drmTuning();
    for (double f : {47.1, 87.6, 174.1}) {
        const double ch = drmChannelMhz(f) * 1e6;
        const OffsetPlan p = planOffset(ch, t.sampleRate, 20e6);
        CHECK(p.ok, "offset tuning plans at %.1f MHz", f);
        CHECK(p.offsetHz > ch / 2, "the DC spike (%.0f Hz from the channel centre) is outside the %.0f Hz DRM+ channel at %.1f MHz", p.offsetHz, ch, f);
        CHECK(p.rateHz / 2 >= p.offsetHz + ch / 2, "the rate %.0f carries the whole channel beside the offset", p.rateHz);
    }
    // the old width at VHF: the spike inside a DRM+ channel (what the fix removes)
    const OffsetPlan old = planOffset(0.02e6, t.sampleRate, 20e6);
    CHECK(old.offsetHz < 0.1e6 / 2, "with 20 kHz the DC spike lands %.0f Hz from the centre, inside DRM+", old.offsetHz);
    CHECK(kDrmPlusMinRateHz >= 100000, "DRM+ asks a fixed-rate radio for at least 100 ksps");
    return testSummary("drm_width");
}
