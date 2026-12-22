// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A small GRIB2 reader (WMO FM 92) for the wind forecasts of the radiosonde landing predictor (docs/SONDE-PREDICT-5.5.md): what the NOAA
// NOMADS filter sends for GFS pressure levels. Grid template 3.0 (latitude / longitude), product template 4.0, data templates 5.0 (simple
// packing), 5.2 (complex packing) and 5.3 (complex packing with spatial differencing, order 1 and 2), no bitmap. Anything else is refused
// with a message that names the template.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 {
namespace grib2 {

struct Field {
    int discipline = 0, category = 0, number = 0;   // 0 / 2 / 2 = UGRD, 0 / 2 / 3 = VGRD, 0 / 3 / 5 = HGT
    int levelType = 0;                               // 100: isobaric surface
    double levelValue = 0;                           // Pa for level type 100
    int nx = 0, ny = 0;
    double lat1 = 0, lon1 = 0;                       // the first grid point (degrees; longitude as the file has it, often 0..360)
    double dLat = 0, dLon = 0;                       // signed: the scanning direction is applied
    std::vector<float> v;                            // row-major from (lat1, lon1), longitude fastest
    double refUnix = 0;                              // reference time of the run
    int fcstHours = 0;                               // forecast hour
};

// Every field of every message of the file. False with err (and out cleared) when the file is not GRIB2, is cut short or uses a template
// that is not supported.
bool parse(const std::vector<uint8_t>& bytes, std::vector<Field>& out, std::string& err);

}  // namespace grib2
}  // namespace dect2
