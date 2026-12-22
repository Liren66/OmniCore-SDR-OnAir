// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NOAA GFS pressure-level winds straight from NOMADS (https://nomads.ncep.noaa.gov, NOAA / NCEP, public domain) for the landing
// predictor: the URL of the grid-subset filter (a 0.25 degree GFS file cut to a small box, a few levels) and the turn of the GRIB2 answer
// (core/include/dect2/sonde/grib2.h) into ForecastWinds. Nothing here touches the network.
#pragma once
#include "dect2/sonde/grib2.h"
#include "dect2/sonde/sonde_predict.h"
#include <string>
#include <utility>
#include <vector>

namespace dect2 {
namespace sondepred {

// The newest GFS run that is usually posted (4.5 h after its time, runs every 6 h), runBackH hours earlier on a retry, and the forecast hour
// (3 h steps, 0..384) nearest unixT. The box holds the points padded by 0.5 degrees, longitude 0..360 as NOMADS wants it, never wider than
// 10 degrees (a spread-out set keeps the side of its first point; no wrap over the date line). A set with points on both sides of 0 E takes
// the whole 0..360 band of its latitudes instead (one request; a box cannot cross 0 / 360). Levels from
// openMeteoLevelsHpa(); UGRD, VGRD and HGT.
std::string nomadsUrl(const std::vector<std::pair<double, double>>& pts, double unixT, double nowUnix, int runBackH,
                      const std::string& base = "https://nomads.ncep.noaa.gov");

// One column per point (the nearest grid node, two points on one node give one column), one time (run plus forecast hour), levels sorted
// by height. A point more than 1.5 grid cells outside a field's grid gets no column (it is not read from the edge node). False with err when the fields hold no level with HGT, UGRD and VGRD together; err is "not a GRIB2 file" for an empty field
// list (parse() gives that message for HTML).
bool gribToForecast(const std::vector<grib2::Field>& f, const std::vector<std::pair<double, double>>& pts, ForecastWinds& out, std::string& err);

}  // namespace sondepred
}  // namespace dect2
