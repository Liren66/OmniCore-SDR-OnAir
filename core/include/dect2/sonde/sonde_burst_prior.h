// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde landing predictor 5.5: where a climbing sonde will burst and how fast it will fall. The settings give the defaults; the
// bursts, fall rates and climb rates the launch site's earlier sondes showed replace them (median and spread); a burst timer
// (a sonde with a cut-down timer) caps the burst height at what the climb can reach before it fires.
#pragma once
#include "dect2/sonde/sonde_sites.h"
#include <string>

namespace dect2 {
namespace sondepred {

struct BurstPrior {
    double burstM = 30000, burstSigM = 2400;   // burst height and its 1-sigma, metres
    double K = 5.0, kSigRel = 0.15;            // sea-level descent rate (m/s) and its relative 1-sigma
    double climbMs = 0;                        // the site's median climb rate, 0 = none known
    double killUnix = 0;                       // when the timer fires (unix s), 0 = no timer
    std::string from = "settings";             // "settings", "site" or "timer"
};

// burstKillS < 0: no timer. altM / climbMs: the sonde's height and measured climb rate now (climbMs <= 0: unknown, 5 m/s is assumed).
// site may be null. A site needs 3 values of a kind before they count.
BurstPrior burstPrior(int burstKillS, double nowUnix, double altM, double climbMs, const SondeSite* site, double settingsBurstM, double settingsK);

// Median and spread (IQR / 1.349) of a list; n = 0 gives 0, 0.
void medianSigma(std::vector<float> v, double& med, double& sig);

}  // namespace sondepred
}  // namespace dect2
