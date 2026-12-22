// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// sens_sweep registry entries added for the 3.9 sensitivity pass D (docs/SENSITIVITY-3.9-D.md), used by tests/sens/test_sens39d.cpp.
// Same conventions as sens_modes.h: the mode's own test signal (noise free), the receiver set up as the engine sets it up, "valid
// output" = the receiver's own count of units whose check passed. SNR = active signal power against the noise in bwHz.
#pragma once
#include "sens_modes.h"
#include "dect2/ale/ale_rx.h"
#include "dect2/ale/ale_tel.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/dvbs/dvbs_tel.h"
#include "dect2/edacs/edacs_gen.h"
#include "dect2/edacs/edacs_rx.h"
#include "dect2/edacs/edacs_tel.h"
#include "dect2/fusion/fusion_gen.h"
#include "dect2/mpt1327/mpt1327_engine.h"
#include "dect2/mpt1327/mpt1327_gen.h"
#include "dect2/pager/pager_rx.h"
#include "dect2/pager/pager_tel.h"
#include "dect2/smartnet/smartnet_gen.h"
#include "dect2/smartnet/smartnet_rx.h"
#include "dect2/smartnet/smartnet_tel.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "dect2/wxsat/wxsat_tel.h"

namespace sens {

struct AptRx : WxsatReceiver { AptRx() : WxsatReceiver(0) {} };   // NOAA APT profile

// a finite test signal repeated until n samples
inline Sig repeatTo(const Sig& one, size_t n) {
    Sig v; v.reserve(n);
    while (v.size() < n && !one.empty()) v.insert(v.end(), one.begin(), one.begin() + (long)std::min(one.size(), n - v.size()));
    v.resize(n);
    return v;
}

// the pass D modes (sens_modes_d.cpp: compiled once into onair_sens_modes; it was compiled again in each of the 15 sensitivity tests, 50-60 s each)
std::vector<Mode> extraModesD();

} // namespace sens
