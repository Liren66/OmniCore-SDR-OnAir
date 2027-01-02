// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Only the tuned channel" (#1061): how wide the channel at the dial is in every mode. Engine::setOnlyTuned() filters the first mode's samples to it.
#pragma once

namespace dect2 {

struct TunedWidth {
    double loHz = 0, hiHz = 0;   // the channel about the dial
    double transHz = 0;          // the filter's stop band begins this far outside it
};

struct TunedWidthInput {
    double dialHz = 0;            // the frequency on the dial
    double channelMhz = 0;        // the channel width the engine runs with (DVB-T2, DVB-T, ATSC 3.0, DTMB; TuneSettings::signalBwMhz)
    double isdbtMhz = 6;          // TuneSettings::isdbtBwMhz
    double captureMhz = 0;        // TuneSettings::bandwidthMhz: a DVB-S carrier whose symbol rate is not known yet can be this wide
    double symbolRate = 0;        // DVB-S / S2: the symbol rate that was typed in, 0 = automatic
};

// False for a mode that has no channel of its own: General, the spectrum analysers, QO-100, Internet TV, the measurement tools and the plugins
bool onlyTunedMode(int stdMode);
// The channel of an engine standard (Engine::setStandard); false when onlyTunedMode() is
bool tunedWidth(int stdMode, const TunedWidthInput& in, TunedWidth& out);

} // namespace dect2
