// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Burst and fall-rate priors: see sonde_burst_prior.h.
#include "dect2/sonde/sonde_burst_prior.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace sondepred {

namespace {
double quantile(const std::vector<float>& s, double q) {   // s sorted, non-empty; linear between neighbours
    const double x = q * (double)(s.size() - 1);
    const size_t i = (size_t)x;
    const double u = x - (double)i;
    return i + 1 < s.size() ? s[i] + u * (s[i + 1] - s[i]) : s[i];
}

// Student t, 97.5 % quantile, for df 1..30 (1.96 beyond).
double t975(size_t df) {
    static const double t[30] = {12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228,
                                 2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086,
                                 2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042};
    return df >= 1 && df <= 30 ? t[df - 1] : 1.96;
}
}  // namespace

void medianSigma(std::vector<float> v, double& med, double& sig) {
    med = 0; sig = 0;
    if (v.empty()) return;
    std::sort(v.begin(), v.end());
    med = quantile(v, 0.5);
    const double n = (double)v.size();
    double spread = (quantile(v, 0.75) - quantile(v, 0.25)) / 1.349;
    if (v.size() >= 2) {
        double mean = 0, ss = 0;
        for (float x : v) mean += x;
        mean /= n;
        for (float x : v) ss += (x - mean) * (x - mean);
        spread = std::max(spread, std::sqrt(ss / (n - 1)));
    }
    // The next flight scatters wider than the few seen so far: widen the spread for one new flight
    // and for how few flights there are (Student t against the normal 1.96).
    sig = spread * std::sqrt(1.0 + 1.0 / n) * t975(v.size() - 1) / 1.96;
}

BurstPrior burstPrior(int burstKillS, double nowUnix, double altM, double climbMs, const SondeSite* site, double settingsBurstM, double settingsK) {
    BurstPrior p;
    p.burstM = settingsBurstM; p.K = settingsK;
    double med, sig;
    if (site) {
        if (site->burstsM.size() >= 3) {
            medianSigma(site->burstsM, med, sig);
            p.burstM = med; p.burstSigM = std::max(500.0, sig); p.from = "site";
        }
        if (site->fallK.size() >= 3) {
            medianSigma(site->fallK, med, sig);
            p.K = med; p.kSigRel = med > 0 ? std::max(0.05, sig / med) : 0.15;
        }
        if (site->climbMs.size() >= 3) {
            medianSigma(site->climbMs, med, sig);
            p.climbMs = med;
        }
    }
    if (burstKillS >= 0) {
        p.killUnix = nowUnix + burstKillS;
        const double c = climbMs > 0 ? climbMs : (p.climbMs > 0 ? p.climbMs : 5.0);   // the measured climb first, then the site's median
        const double cap = altM + c * burstKillS;
        if (cap < p.burstM) {
            p.burstM = cap; p.from = "timer";
            // the climb rate is known to about 4 %, so the height at the timer is known to about 4 % of the climb that is left
            p.burstSigM = std::max(200.0, 0.04 * c * burstKillS);
        }
    }
    return p;
}

}  // namespace sondepred
}  // namespace dect2
