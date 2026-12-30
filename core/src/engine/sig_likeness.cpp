// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The comparison of sig_likeness.h. tools/fit_likeness.py has the same formula (loglik, report) and the same constants.
#include "sig_likeness.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace sigid {

constexpr double kOutlier = 0.12;       // the share of values that follow no rule: what one odd feature can cost
constexpr double kSpan = 10, kPoor = 24;   // log-likelihood: behind the best by kSpan is no likeness; the best itself worse than usual by kPoor is none either

static double logLikelihood(const Likeness& k, const std::vector<float>& v) {
    double ll = 0;
    for (int j = 0; j < kLikeFeatures; j++) {
        const double p = k.present[j] / 100;
        if (std::isnan(v[(size_t)j])) { ll += kLikeFound[j] * std::log(1 - p); continue; }
        const double u = (v[(size_t)j] - k.mid[j]) / k.spread[j], g = (1 - kOutlier) * std::exp(-0.5 * u * u) / (k.spread[j] * 2.5066) * kLikeRange[j] + kOutlier;
        ll += kLikeFound[j] * std::log(p) + kLikeWeight[j] * std::log(g);
    }
    return ll + kLikeMods * std::log(k.mods[(size_t)v[kLikeFeatures] & 15] / 100);
}

std::vector<LikeScore> likeness(const std::vector<float>& v, double& good) {
    std::vector<LikeScore> out;
    good = 0;
    if (v.size() != (size_t)kLikeFeatures + 1) return out;
    double top = -1e9, usual = 0;
    for (int i = 0; i < kLikenessCount; i++) {
        const Likeness& k = kLikeness[i];
        const double ll = logLikelihood(k, v);
        if (out.empty() || std::strcmp(out.back().modeId, k.modeId) || std::strcmp(out.back().subId, k.subId)) out.push_back({k.modeId, k.subId, ll});
        else out.back().like = std::max(out.back().like, ll);
        if (ll > top) { top = ll; usual = k.usual; }
    }
    good = std::clamp(1 + (top - usual) / kPoor, 0.0, 1.0);
    for (LikeScore& s : out) s.like = std::max(0.0, 1 - (top - s.like) / kSpan);
    return out;
}

} // namespace sigid
} // namespace dect2
