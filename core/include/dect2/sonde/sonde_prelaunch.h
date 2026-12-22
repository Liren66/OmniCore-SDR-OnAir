// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde landing predictor 5.5: a flight that has not started. From a launch site and a launch time: the climb at the prior's rate,
// the burst from the prior, the descent, all in the forecast (and the winds other sondes measured) at that time.
#pragma once
#include "dect2/sonde/sonde_burst_prior.h"
#include "dect2/sonde/sonde_predict.h"

namespace dect2 {

// Invalid when env has neither a forecast nor a wind bank. The prediction's seconds are counted from the launch.
SondePrediction predictFromSite(double siteLat, double siteLon, double siteAltM, double launchUnix, const sondepred::BurstPrior& prior,
                                const SondePredictOpts& o, const SondePredictEnv& env);

}  // namespace dect2
