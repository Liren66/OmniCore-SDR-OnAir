// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel widths of "Only the tuned channel" (only_tuned.h)
#include "dect2/engine/only_tuned.h"
#include "dect2/engine/mode_tuning.h"
#include <algorithm>

namespace dect2 {
namespace {

// Modes whose ModeTuning::bandwidthMhz is the band they watch, not one channel of it: the channel, kHz about the dial, and where the figure is from.
struct Row { int std; double lo, hi; };
constexpr Row kRows[] = {
    {18, -12.5, 12.5},     // ACARS: the 25 kHz VHF airband channels (ICAO Annex 10 vol. V)
    {28, -12.5, 12.5},     // airband voice: 25 kHz, an 8.33 kHz channel lies inside
    {29, -12.5, 12.5},     // VDL Mode 2: 25 kHz (ICAO Annex 10 vol. III)
    {84, -12.5, 12.5},     // VDL Mode 4: 25 kHz (ETSI EN 301 842)
    {157, -12.5, 12.5},    // marine VHF: 25 kHz (ITU-R M.1084)
    {213, -12.5, 12.5},    // ATIS: the same marine channels
    {65, -50, 50},         // VDES: a VDE-TER channel is up to 100 kHz (ITU-R M.2092)
    {30, -125, 125},       // ISM sensors: a sensor's drift and FSK shift; the width the "sensors" mode captures
    {37, 0, 3},            // HFDL: the 1440 Hz subcarrier's 2.4 kHz above the dial (ARINC 635)
    {41, -100, 100},       // GSM-R: 200 kHz carriers (3GPP TS 45.005)
    {71, -100, 100},       // NB-IoT: one 180 kHz resource block on the 100 kHz raster (3GPP TS 36.101)
    {59, -5000, 5000},     // 5G NR: the sync block is up to 7.2 MHz wide (20 resource blocks of 30 kHz, 3GPP TS 38.211)
    {48, -12.5, 12.5},     // TETRA: 25 kHz (ETSI EN 300 392-2)
    {46, -12.5, 12.5},     // Orbcomm: 4800 bit/s downlinks, with the Doppler shift at 137 MHz
    {73, -250, 250},       // LoRa: up to 500 kHz
    {158, -12.5, 12.5},    // Horus balloons: a few kHz, and the transmitter's drift
    {214, -6, 6},          // shortwave broadcast: 9 or 10 kHz AM channels
    {247, -100, 100},      // Inmarsat BGAN: 200 kHz forward carriers (ETSI TS 102 744)
    {342, -5, 5},          // CB: 10 kHz channels
    {343, -12.5, 12.5},    // FRS / GMRS: 12.5 and 25 kHz
    {344, -6.25, 6.25},    // PMR446: 12.5 kHz (ETSI EN 303 405)
    {345, -12.5, 12.5},    // amateur FM, up to 25 kHz
    {346, -3.5, 3.5},      // HF voice: one sideband, either side of the dial
    {347, -12.5, 12.5},    // MDC-1200 on FM voice channels
    {349, -12.5, 12.5},    // FleetSync, the same
    {348, -100, 100},      // wireless microphones: 200 kHz (ETSI EN 300 422)
    {552, -12.5, 12.5}, {553, -12.5, 12.5}, {559, -12.5, 12.5}, {560, -12.5, 12.5}, {564, -12.5, 12.5},   // single satellite carriers, with their Doppler shift
    {554, -12.5, 12.5},    // UHF SATCOM: 5 and 25 kHz channels
    {561, -12.5, 12.5},    // Gonets: the skimmer's 25 kHz channels
    {562, -15.625, 15.625},   // Tiantong: 31.25 kHz, as GMR-1
    {555, -15.625, 15.625}, {913, -15.625, 15.625},   // Thuraya: 31.25 kHz (ETSI TS 101 376-5-2)
};

} // namespace

bool onlyTunedMode(int m) {
    if (m < 0 || isPluginStd(m)) return false;
    if (m == 43 || m == 44 || m == 55 || m == 57 || m == 211) return false;   // the spectrum analysers, QO-100, General, Internet TV
    if (m >= 754 && m <= 784) return false;                                  // the measurement tools
    return m <= 7 || modeTuning(m);
}

bool tunedWidth(int m, const TunedWidthInput& in, TunedWidth& w) {
    if (!onlyTunedMode(m)) return false;
    const auto about = [&w](double widthHz) { w.loHz = -widthHz / 2; w.hiHz = widthHz / 2; };
    const ModeTuning* mt = m >= 8 ? modeTuning(m) : nullptr;
    if (m <= 2 || m == 5 || m == 9) about((in.channelMhz > 0 ? in.channelMhz : 8) * 1e6);
    else if (m == 3) about(6e6);                                             // ATSC (A/53)
    else if (m == 4) about(1.712e6);                                         // DAB: the ensembles' spacing (ETSI EN 300 401)
    else if (m == 6) about((in.isdbtMhz > 0 ? in.isdbtMhz : 6) * 1e6);
    else if (m == 7) about(250e3);                                           // FM: +-75 kHz deviation with RDS, the width the FM mode asks for
    else if (m == 8) about(in.symbolRate > 0 ? 1.35 * in.symbolRate + 200e3 : std::max(in.captureMhz, mt->bandwidthMhz) * 1e6);   // roll-off 0.35 and the LNB's drift
    else if (m == 12) about(in.dialHz > 30e6 ? 100e3 : 20e3);                // DRM30 up to 20 kHz, DRM+ 96 kHz (ETSI ES 201 980)
    else if (m == 15) about(in.dialHz > 1e9 ? 190e3 : 25e3);                 // radiosondes: the 400 MHz ones, and the wide ones at 1680 MHz
    else if (mt->tuneOffsetHz > 0 && mt->tuneOffsetHz <= 20e3 && mt->bandwidthMhz <= 6e-3) about(2 * mt->bandwidthMhz * 1e6);   // HF data: the width of one sideband, on either side of the dial
    else about(mt->bandwidthMhz * 1e6);
    for (const Row& r : kRows) if (r.std == m) { w.loHz = r.lo * 1e3; w.hiHz = r.hi * 1e3; }
    w.transHz = std::clamp(0.2 * (w.hiHz - w.loHz), 500.0, 400e3);
    return true;
}

} // namespace dect2
