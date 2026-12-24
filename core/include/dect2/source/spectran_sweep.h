// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Aaronia SPECTRAN V6 ECO sweeping by itself ("spectranv6eco/sweepsa" of the RTSA API): the device hops and computes the spectra, and
// hands over finished ones, with the device's ultra fast sweep if the radio setting says so (docs/SPECTRAN-V6.md). They come out as the
// sweep::Sweep the sweep panel works with, so nothing is captured or transformed on the computer.
#pragma once
#include "dect2/source/source.h"
#include "dect2/sweep/sweep.h"
#include <atomic>
#include <functional>
#include <string>

namespace dect2 {
namespace native {

// true: this entry of the radio list can sweep by itself (the RX entry of a V6 ECO, with the RTSA API there)
bool spectranSweeps(const DeviceInfo& d);

// Sweeps c.startHz to c.stopHz with bins of c.binHz (the device's resolution bandwidth is twice that) until cancel is set, onSweep returns
// false or c.maxSweeps are done. The spectra of c.dwellSec (at least 0.1 s) are averaged into each Sweep that is handed over: its dB are
// relative to the reference level the gain slider sets (t.gainDb, as for the samples: 0 dB is that level), elapsedSec is the time the
// device took for one of its sweeps, averages how many went in. false: err says why ("cancelled" when cancel was set).
bool runSpectranSweep(const DeviceInfo& d, const TuneSettings& t, const sweep::SweepConfig& c, const std::function<bool(const sweep::Sweep&)>& onSweep,
                      std::string& err, const std::atomic<bool>* cancel = nullptr);

}  // namespace native
}  // namespace dect2
