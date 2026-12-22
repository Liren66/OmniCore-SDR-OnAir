// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Multi-model Open-Meteo winds for the landing predictor: the URL, the parser and the combination (sonde_wx_models.h).
#include "dect2/sonde/sonde_wx_models.h"
#include "dect2/common/timecompat.h"
#include "dect2/mcp/mcp.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dect2 {
namespace sondepred {

const std::vector<WxModel>& wxModels() {
    static const std::vector<WxModel> m = {{"gfs_seamless", "GFS"}, {"ecmwf_ifs025", "ECMWF IFS"}, {"icon_seamless", "ICON"}};
    return m;
}

namespace {
const int kNearM[4] = {10, 80, 120, 180};
const char* kBest = "best_match";

std::string hourText(double t) {
    struct tm g; gmTime((time_t)t, &g);
    char b[32]; std::snprintf(b, sizeof b, "%04d-%02d-%02dT%02d:00", g.tm_year + 1900, g.tm_mon + 1, g.tm_mday, g.tm_hour);
    return b;
}

// the hourly array "<name>_<model>" when it is an array
const mcp::Json* series(const mcp::Json& h, const char* name, int level, const char* unit, const std::string& model) {
    char k[96];
    std::snprintf(k, sizeof k, "%s_%d%s_%s", name, level, unit, model.c_str());
    const mcp::Json* a = h.get(k);
    return a && a->isArr() ? a : nullptr;
}
bool numAt(const mcp::Json* a, size_t i, double& v) {
    if (!a || i >= a->arr.size() || !a->arr[i].isNum() || !std::isfinite(a->arr[i].num)) return false;
    v = a->arr[i].num;
    return true;
}
bool windAt(const mcp::Json* s, const mcp::Json* d, size_t i, double& ve, double& vn) {
    double sp, dr;
    if (!numAt(s, i, sp) || !numAt(d, i, dr)) return false;
    dr *= 3.14159265358979323846 / 180.0;
    ve = -sp * std::sin(dr); vn = -sp * std::cos(dr);   // "from" direction
    return true;
}
void sortLevels(ForecastWinds::Column& c) {
    for (auto& L : c.levels) std::sort(L.begin(), L.end(), [](const ForecastWinds::Level& a, const ForecastWinds::Level& b) { return a.zM < b.zM; });
}
// drop the times with fewer than two levels; false when none is left
bool tidy(ForecastWinds::Column& c) {
    ForecastWinds::Column k; k.lat = c.lat; k.lon = c.lon;
    for (size_t i = 0; i < c.times.size(); i++) if (c.levels[i].size() >= 2 && c.times[i] > 0) { k.times.push_back(c.times[i]); k.levels.push_back(c.levels[i]); }
    c = k;
    return !c.times.empty();
}
}  // namespace

std::string openMeteoMultiUrl(const std::vector<std::pair<double, double>>& pts, double unixT, double hoursAhead, const std::string& base) {
    std::string la, lo, v, m;
    char b[160];
    for (const auto& p : pts) {
        std::snprintf(b, sizeof b, "%s%.2f", la.empty() ? "" : ",", p.first); la += b;
        std::snprintf(b, sizeof b, "%s%.2f", lo.empty() ? "" : ",", p.second); lo += b;
    }
    for (int h : kNearM) {
        std::snprintf(b, sizeof b, "%swind_speed_%dm,wind_direction_%dm", v.empty() ? "" : ",", h, h);
        v += b;
    }
    for (int l : openMeteoLevelsHpa()) {
        std::snprintf(b, sizeof b, ",wind_speed_%dhPa,wind_direction_%dhPa,geopotential_height_%dhPa", l, l, l);
        v += b;
    }
    for (const WxModel& w : wxModels()) { m += w.id; m += ","; }
    m += kBest;
    const double s = std::floor(unixT / 3600.0) * 3600.0;
    return base + "/v1/forecast?latitude=" + la + "&longitude=" + lo + "&hourly=" + v + "&models=" + m +
           "&wind_speed_unit=ms&timeformat=unixtime&start_hour=" + hourText(s - 3 * 3600.0) + "&end_hour=" + hourText(s + std::max(1.0, hoursAhead) * 3600.0);
}

bool parseOpenMeteoMulti(const std::string& json, std::vector<ForecastWinds>& perModel, ForecastWinds& nearGround, std::string& err) {
    perModel.clear(); nearGround = ForecastWinds(); nearGround.source = "Open-Meteo near-ground";
    mcp::Json j;
    if (!mcp::parseJson(json, j, err)) { err = "the forecast is not JSON (" + err + ")"; return false; }
    std::vector<const mcp::Json*> objs;
    if (j.isArr()) for (const auto& x : j.arr) objs.push_back(&x);
    else objs.push_back(&j);
    const std::vector<int> lev = openMeteoLevelsHpa();
    const std::vector<WxModel>& models = wxModels();
    std::vector<ForecastWinds> pm(models.size());
    for (size_t m = 0; m < models.size(); m++) pm[m].source = models[m].name;
    for (const mcp::Json* o : objs) {
        if (!o->isObj()) continue;
        if (o->boolOr("error", false)) { err = "Open-Meteo: " + o->strOr("reason", "error"); return false; }
        const mcp::Json* h = o->get("hourly");
        const mcp::Json* tm = h ? h->get("time") : nullptr;
        if (!tm || !tm->isArr() || tm->arr.empty()) continue;
        const double lat = o->numOr("latitude", 999), lon = o->numOr("longitude", 999), elev = o->numOr("elevation", 0);
        if (!(std::fabs(lat) <= 90) || !(std::fabs(lon) <= 180) || !std::isfinite(elev) || std::fabs(elev) > 10000) continue;   // elevation is added to the near-ground heights
        const size_t nt = tm->arr.size();
        ForecastWinds::Column base; base.lat = lat; base.lon = lon;
        base.times.resize(nt); base.levels.assign(nt, {});
        for (size_t i = 0; i < nt; i++) base.times[i] = tm->arr[i].isNum() ? tm->arr[i].num : 0;
        for (size_t m = 0; m < models.size(); m++) {
            ForecastWinds::Column c = base;
            for (int l : lev) {
                const mcp::Json *s = series(*h, "wind_speed", l, "hPa", models[m].id), *d = series(*h, "wind_direction", l, "hPa", models[m].id),
                                *z = series(*h, "geopotential_height", l, "hPa", models[m].id);
                if (!s || !d || !z) continue;
                for (size_t i = 0; i < nt; i++) {
                    ForecastWinds::Level L; double zz;
                    if (!numAt(z, i, zz) || !windAt(s, d, i, L.ve, L.vn)) continue;   // null: this model has no such level here
                    L.zM = zz;
                    c.levels[i].push_back(L);
                }
            }
            sortLevels(c);
            if (tidy(c)) pm[m].cols.push_back(c);
        }
        ForecastWinds::Column g = base;
        for (int hm : kNearM) {
            const mcp::Json *s = series(*h, "wind_speed", hm, "m", kBest), *d = series(*h, "wind_direction", hm, "m", kBest);
            if (!s || !d) continue;
            for (size_t i = 0; i < nt; i++) {
                ForecastWinds::Level L;
                if (!windAt(s, d, i, L.ve, L.vn)) continue;
                L.zM = elev + hm;
                g.levels[i].push_back(L);
            }
        }
        sortLevels(g);
        if (tidy(g)) nearGround.cols.push_back(g);
    }
    for (auto& w : pm) if (!w.cols.empty()) perModel.push_back(w);
    if (perModel.empty()) { if (err.empty()) err = "the forecast has no pressure-level winds"; nearGround = ForecastWinds(); return false; }
    return true;
}

ForecastWinds combineModels(const std::vector<ForecastWinds>& models, const ForecastWinds* nearGround, double floorSigmaMs, double singleSigmaMs,
                            double nearGroundSigmaMs) {
    ForecastWinds out;
    if (models.empty()) return out;
    const ForecastWinds& ref = models[0];
    for (size_t m = 0; m < models.size(); m++) {
        if (m) out.source += " + ";
        out.source += models[m].source;
    }
    out.fetchedUnix = ref.fetchedUnix;
    for (const ForecastWinds::Column& rc : ref.cols) {
        ForecastWinds::Column c; c.lat = rc.lat; c.lon = rc.lon; c.times = rc.times;
        c.levels.resize(rc.times.size());
        // the near-ground column of this point (the nearest)
        const ForecastWinds::Column* ng = nullptr;
        if (nearGround) {
            double best = 1e30;
            for (const auto& g : nearGround->cols) {
                const double d = std::hypot(g.lat - rc.lat, (g.lon - rc.lon) * std::cos(rc.lat * 3.14159265358979323846 / 180.0));
                if (d < best) { best = d; ng = &g; }
            }
        }
        for (size_t ti = 0; ti < rc.times.size(); ti++) {
            const double t = rc.times[ti];
            std::vector<ForecastWinds::Level> L;
            for (const ForecastWinds::Level& rl : rc.levels[ti]) {
                double se = 0, sn = 0, qe = 0, qn = 0; int n = 0;
                for (const ForecastWinds& mdl : models) {
                    double e, v;
                    if (!mdl.at(rc.lat, rc.lon, rl.zM, t, e, v)) continue;
                    se += e; sn += v; qe += e * e; qn += v * v; n++;
                }
                if (n == 0) continue;
                ForecastWinds::Level o; o.zM = rl.zM; o.ve = se / n; o.vn = sn / n;
                if (n == 1) o.sig = singleSigmaMs;
                else {
                    const double ve = std::max(0.0, qe / n - (se / n) * (se / n)), vv = std::max(0.0, qn / n - (sn / n) * (sn / n));
                    o.sig = std::max(floorSigmaMs, std::sqrt(0.5 * (ve + vv)));
                }
                L.push_back(o);
            }
            if (ng && !ng->times.empty()) {
                size_t k = 0;   // the near-ground time nearest to t
                for (size_t q = 1; q < ng->times.size(); q++) if (std::fabs(ng->times[q] - t) < std::fabs(ng->times[k] - t)) k = q;
                std::vector<ForecastWinds::Level> add;
                double top = -1e9;
                for (const ForecastWinds::Level& gl : ng->levels[k]) {
                    ForecastWinds::Level o; o.zM = gl.zM; o.sig = nearGroundSigmaMs;
                    double e, v;
                    if (!nearGround->at(rc.lat, rc.lon, gl.zM, t, e, v)) continue;
                    o.ve = e; o.vn = v;
                    add.push_back(o); top = std::max(top, gl.zM);
                }
                if (!add.empty()) {
                    L.erase(std::remove_if(L.begin(), L.end(), [&](const ForecastWinds::Level& x) { return x.zM <= top; }), L.end());
                    L.insert(L.end(), add.begin(), add.end());
                }
            }
            std::sort(L.begin(), L.end(), [](const ForecastWinds::Level& a, const ForecastWinds::Level& b) { return a.zM < b.zM; });
            c.levels[ti] = L;
        }
        out.cols.push_back(c);
    }
    return out;
}

}  // namespace sondepred
}  // namespace dect2
