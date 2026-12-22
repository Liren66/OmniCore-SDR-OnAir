// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Before-launch flights: see sonde_prelaunch.h.
#include "dect2/sonde/sonde_prelaunch.h"

namespace dect2 {

SondePrediction predictFromSite(double siteLat, double siteLon, double siteAltM, double launchUnix, const sondepred::BurstPrior& prior,
                                const SondePredictOpts& o, const SondePredictEnv& env) {
    const bool haveFc = env.forecast && !env.forecast->empty();
    if (!haveFc && !env.bank) return SondePrediction();
    const double c = prior.climbMs > 0 ? prior.climbMs : 5.0;
    SondeLandTracker t;
    for (int i = 0; i < 3; i++) t.addFix(launchUnix + 10.0 * i, siteLat, siteLon, siteAltM + c * 10.0 * i);
    SondePredictOpts q = o;
    q.useKalman = false;   // the three fixes stand still sideways: no drift to correct the winds with
    q.useAscent = false;
    if (!env.ground) q.groundM = siteAltM;
    SondePredictEnv e = env;
    e.burst = &prior;
    SondePrediction P = t.predict(q, e);
    if (P.valid) P.secondsLeft = P.landUnix - launchUnix;
    return P;
}

}  // namespace dect2
