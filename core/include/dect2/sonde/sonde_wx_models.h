// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Several weather models for the landing predictor (docs/SONDE-PREDICT-4.0.md, 5.5): one Open-Meteo request (https://open-meteo.com,
// CC BY 4.0; GFS from NOAA, ECMWF IFS and DWD ICON through Open-Meteo, also CC BY 4.0) asks the pressure-level winds of GFS, ECMWF IFS
// and ICON, and the winds 10 / 80 / 120 / 180 m above the ground of the best-match model. The models are put together into one
// ForecastWinds whose levels carry the spread between the models as their error. Nothing here touches the network.
#pragma once
#include "dect2/sonde/sonde_predict.h"
#include <string>
#include <utility>
#include <vector>

namespace dect2 {
namespace sondepred {

struct WxModel { const char* id; const char* name; };
// the models whose pressure-level winds are combined: id as Open-Meteo wants it in `models=`, name for the panel
const std::vector<WxModel>& wxModels();

// One request for all of wxModels() plus best_match: the pressure levels of openMeteoLevelsHpa() and the 10 / 80 / 120 / 180 m winds, hourly
// from unixT - 3 h to unixT + hoursAhead h (whole hours). Variables come back as <name>_<model id>.
std::string openMeteoMultiUrl(const std::vector<std::pair<double, double>>& pts, double unixT, double hoursAhead = 6,
                              const std::string& base = "https://api.open-meteo.com");

// perModel: one ForecastWinds per model of wxModels() that answered with at least two levels at some time (source = its name); a model with
// null values at a level just has no such level. nearGround: the best-match winds 10 / 80 / 120 / 180 m above each point's elevation
// (levels at elevation + 10 ... 180 m, no pressure levels; empty when the answer holds none). false with err when no model answered.
bool parseOpenMeteoMulti(const std::string& json, std::vector<ForecastWinds>& perModel, ForecastWinds& nearGround, std::string& err);

// The models as one forecast, on the columns, times and level heights of the first one: the mean wind of the models that had the point,
// each level's sig the larger of floorSigmaMs and the spread between them (population variance, (var east + var north) / 2 under the
// root); a single model gets singleSigmaMs. The near-ground levels (their own heights, sig nearGroundSigmaMs) replace the pressure levels
// below the highest of them (those are under the ground or hardly above it). source: the model names joined with " + ". Empty (no columns)
// when models is empty.
ForecastWinds combineModels(const std::vector<ForecastWinds>& models, const ForecastWinds* nearGround, double floorSigmaMs = 1.0,
                            double singleSigmaMs = 2.5, double nearGroundSigmaMs = 1.5);

}  // namespace sondepred
}  // namespace dect2
