// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared winds of the landing predictor 5.5: see core/include/dect2/sonde/sonde_wind_bank.h.
#include "dect2/sonde/sonde_wind_bank.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <tuple>

namespace dect2 {
namespace sondepred {

namespace {
constexpr double kD = 3.14159265358979323846 / 180.0, kR = 6371000.0;
constexpr double kBandM = 150;   // a layer counts when its centre is this close to the height asked for
// metres between two points; the longitude difference wraps at the antimeridian
double distM(double la1, double lo1, double la2, double lo2) {
    double dl = std::fmod(lo2 - lo1, 360.0);
    if (dl > 180) dl -= 360;
    if (dl < -180) dl += 360;
    return std::hypot(dl * kD * kR * std::cos(0.5 * (la1 + la2) * kD), (la2 - la1) * kD * kR);
}
// the values one layer may hold; anything else (NaN, huge numbers) is dropped so that no layer can dominate the weighted mean
bool plausibleLayer(double hM, double ve, double vn, double sigma, double tMid, double lat, double lon) {
    return std::isfinite(hM) && hM >= -500 && hM <= 60000 && std::isfinite(ve) && std::fabs(ve) < 200 && std::isfinite(vn) && std::fabs(vn) < 200 &&
           std::isfinite(sigma) && sigma >= 0 && std::isfinite(tMid) && tMid > 0 && std::isfinite(lat) && std::fabs(lat) <= 90 && std::isfinite(lon) &&
           std::fabs(lon) <= 360;
}
void addLayers(const LayerWinds& w, std::vector<std::tuple<double, WindLayer>>& out) {
    for (size_t i = 0; i < w.layers.size(); i++) {
        const WindLayer& l = w.layers[i];
        const double hM = (w.firstLayer + (double)i + 0.5) * w.layerM;
        if (!l.ok || !plausibleLayer(hM, l.ve, l.vn, l.sigma, l.tMid, l.latMid, l.lonMid)) continue;
        out.emplace_back(hM, l);
    }
}
}  // namespace

void WindBank::put(const std::string& serial, const LayerWinds& asc, const LayerWinds& dsc) {
    if (serial.empty() || serial.find_first_of(" \t\r\n") != std::string::npos) return;
    std::vector<std::tuple<double, WindLayer>> v;
    addLayers(asc, v);
    addLayers(dsc, v);
    if (v.empty()) { e_.erase(serial); return; }
    Entry en;
    for (const auto& x : v) {
        const WindLayer& l = std::get<1>(x);
        Layer a; a.hM = std::get<0>(x); a.ve = l.ve; a.vn = l.vn; a.sigma = l.sigma; a.tMid = l.tMid; a.lat = l.latMid; a.lon = l.lonMid;
        en.layers.push_back(a);
        en.newest = std::max(en.newest, a.tMid);
    }
    std::stable_sort(en.layers.begin(), en.layers.end(), [](const Layer& x, const Layer& y) { return x.hM < y.hM; });
    e_[serial] = en;
    trim();
}

void WindBank::trim() {
    while ((int)e_.size() > kMaxSerials) {
        auto oldest = e_.begin();
        for (auto it = e_.begin(); it != e_.end(); ++it) if (it->second.newest < oldest->second.newest) oldest = it;
        e_.erase(oldest);
    }
}

bool WindBank::at(double hM, double unixT, double lat, double lon, const std::string& exceptSerial, double changePerH, double changePer100Km, double& ve,
                  double& vn, double& sigma) const {
    double sw = 0, se = 0, sn = 0;
    if (!std::isfinite(unixT)) return false;
    for (const auto& kv : e_) {
        if (kv.first == exceptSerial) continue;
        const std::vector<Layer>& ls = kv.second.layers;   // sorted by height: only the band is visited
        auto it = std::lower_bound(ls.begin(), ls.end(), hM - kBandM - 1e-6, [](const Layer& l, double v) { return l.hM < v; });
        for (; it != ls.end() && it->hM <= hM + kBandM + 1e-6; ++it) {
            const Layer& l = *it;
            if (std::fabs(l.hM - hM) > kBandM) continue;
            const double ageS = std::fabs(unixT - l.tMid);
            if (ageS > kMaxAgeS) continue;
            const double dkm = distM(lat, lon, l.lat, l.lon) / 1000.0;
            const double s2 = std::max(1e-4, l.sigma * l.sigma + std::pow(changePerH * ageS / 3600.0, 2) + std::pow(changePer100Km * dkm / 100.0, 2));
            const double w = 1.0 / s2;
            sw += w; se += w * l.ve; sn += w * l.vn;
        }
    }
    if (!(sw > 0)) return false;
    ve = se / sw; vn = sn / sw; sigma = std::sqrt(1.0 / sw);
    return true;
}

void WindBank::forget() { e_.clear(); }

std::string WindBank::save() const {
    std::string s = "ONAIR-WINDBANK 1\n";
    char b[256];
    for (const auto& kv : e_) {
        std::snprintf(b, sizeof b, "S %s %zu\n", kv.first.c_str(), kv.second.layers.size());
        s += b;
        for (const Layer& l : kv.second.layers) {
            std::snprintf(b, sizeof b, "%.1f %.4f %.4f %.4f %.3f %.6f %.6f\n", l.hM, l.ve, l.vn, l.sigma, l.tMid, l.lat, l.lon);
            s += b;
        }
    }
    return s;
}

bool WindBank::load(const std::string& text) {
    e_.clear();
    std::istringstream in(text);
    std::string line;
    if (!std::getline(in, line) || line != "ONAIR-WINDBANK 1") return false;
    std::map<std::string, Entry> m;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::istringstream h(line);
        std::string tag, serial; size_t n = 0;
        if (!(h >> tag >> serial >> n) || tag != "S" || n == 0 || n > 100000) continue;   // not a record header: that line is dropped
        Entry en;
        for (size_t i = 0; i < n; i++) {
            if (!std::getline(in, line)) break;   // the file ends inside the record: keep what was read
            Layer l;
            if (std::sscanf(line.c_str(), "%lf %lf %lf %lf %lf %lf %lf", &l.hM, &l.ve, &l.vn, &l.sigma, &l.tMid, &l.lat, &l.lon) != 7) continue;
            if (!plausibleLayer(l.hM, l.ve, l.vn, l.sigma, l.tMid, l.lat, l.lon)) continue;
            en.layers.push_back(l);
            en.newest = std::max(en.newest, l.tMid);
        }
        if (en.layers.empty()) continue;
        std::stable_sort(en.layers.begin(), en.layers.end(), [](const Layer& x, const Layer& y) { return x.hM < y.hM; });
        m[serial] = en;
    }
    e_.swap(m);
    trim();
    return true;
}

}  // namespace sondepred
}  // namespace dect2
