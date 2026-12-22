// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde landing predictor 5.5: winds shared between sondes. Every sonde's ascent and descent layer winds are kept (per serial); a
// sonde that was heard late, or only on the way down, gets the wind other sondes measured at that height a few hours and a few tens of
// kilometres earlier. Ages are taken against the time of the sonde being predicted (not the wall clock), so recordings replay the same.
#pragma once
#include "dect2/sonde/sonde_predict.h"
#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace dect2 {
namespace sondepred {

class WindBank {
public:
    static constexpr int kMaxSerials = 50;
    static constexpr double kMaxAgeS = 12 * 3600;
    // Replaces that serial's layers. Layers without a fit or with tMid <= 0 (a sonde with no time) are skipped; none left: the serial is
    // dropped. Over kMaxSerials the serial whose newest layer is oldest goes.
    void put(const std::string& serial, const LayerWinds& asc, const LayerWinds& dsc);
    // The blended wind of the layers within 150 m of hM, at most 12 h from unixT, of every serial but exceptSerial. Each layer's error is
    // sqrt(sigma^2 + (changePerH * age_h)^2 + (changePer100Km * dist_km / 100)^2); the blend is inverse-variance. False when none.
    bool at(double hM, double unixT, double lat, double lon, const std::string& exceptSerial, double changePerH, double changePer100Km, double& ve,
            double& vn, double& sigma) const;
    void forget();
    size_t serials() const { return e_.size(); }
    std::string save() const;
    bool load(const std::string& text);   // replaces the contents; false (and empty) when the text is not a saved bank
private:
    struct Layer { double hM = 0, ve = 0, vn = 0, sigma = 0, tMid = 0, lat = 0, lon = 0; };
    struct Entry { std::vector<Layer> layers; double newest = 0; };
    std::map<std::string, Entry> e_;
    void trim();
};

}  // namespace sondepred
}  // namespace dect2
