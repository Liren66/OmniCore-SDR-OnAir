// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Several weather models for the landing predictor (dect2/sonde/sonde_wx_models.h): the Open-Meteo URL, a saved answer (GFS, ECMWF IFS,
// ICON and the best-match winds 10 / 80 / 120 / 180 m above the ground), a model answering with nulls, the combination of the models
// (mean, spread, floor, single model, near-ground levels), the effect of the level error on the landing ellipse, and the fetcher reading
// its cache files (Open-Meteo and NOAA). No network.
#include "dect2/sonde/sonde_predict.h"
#include "dect2/sonde/sonde_wx_models.h"
#include "dect2/mcp/mcp.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::sondepred;

namespace {
std::string dataDir() {
#ifdef DECT2_SOURCE_DIR
    return std::string(DECT2_SOURCE_DIR) + "/tests/data/sonde/predict/";
#else
    return "tests/data/sonde/predict/";
#endif
}
std::string readFile(const std::string& p) { std::ifstream f(p, std::ios::binary); std::stringstream s; s << f.rdbuf(); return s.str(); }
bool endsWith(const std::string& s, const std::string& e) { return s.size() >= e.size() && s.compare(s.size() - e.size(), e.size(), e) == 0; }

// a model with the same wind (ve, vn) at every level of one column, two times
ForecastWinds flat(const char* name, double ve, double vn, double lat = 54.75, double lon = 25.25) {
    ForecastWinds F; F.source = name;
    ForecastWinds::Column c; c.lat = lat; c.lon = lon; c.times = {1.7e9, 1.7e9 + 3600};
    std::vector<ForecastWinds::Level> L;
    for (double z = 0; z <= 30000; z += 1000) { ForecastWinds::Level l; l.zM = z; l.ve = ve; l.vn = vn; L.push_back(l); }
    c.levels = {L, L};
    F.cols.push_back(c);
    return F;
}
// the sample answer with every array of one model's variables set to null (a model that did not answer)
std::string nullModel(const std::string& json, const std::string& suffix) {
    mcp::Json j; std::string err;
    mcp::parseJson(json, j, err);
    for (auto& pt : j.arr) {
        const mcp::Json* h = pt.get("hourly");
        if (!h) continue;
        mcp::Json& hh = const_cast<mcp::Json&>(*h);
        for (auto& kv : hh.obj) if (endsWith(kv.first, suffix)) for (auto& v : kv.second.arr) v = mcp::Json::null();
    }
    return j.dump();
}
bool increasing(const std::vector<ForecastWinds::Level>& L) {
    for (size_t i = 1; i < L.size(); i++) if (!(L[i].zM > L[i - 1].zM)) return false;
    return true;
}
}  // namespace

int main() {
    // ---- the models and the URL
    {
        const auto& m = wxModels();
        CHECK(m.size() == 3 && std::string(m[0].id) == "gfs_seamless" && std::string(m[1].id) == "ecmwf_ifs025" && std::string(m[2].id) == "icon_seamless", "model list");
        CHECK(std::string(m[0].name) == "GFS" && std::string(m[1].name) == "ECMWF IFS" && std::string(m[2].name) == "ICON", "model names");
        const std::string u = openMeteoMultiUrl({{54.75, 25.25}, {54.5, 25.0}}, 1797843600 + 1800, 6);   // 2026-12-21 09:30 UTC
        CHECK(u.rfind("https://api.open-meteo.com/v1/forecast?", 0) == 0, "url start '%s'", u.substr(0, 60).c_str());
        CHECK(u.find("latitude=54.75,54.50&longitude=25.25,25.00") != std::string::npos, "points");
        CHECK(u.find("&models=gfs_seamless,ecmwf_ifs025,icon_seamless,best_match") != std::string::npos, "models");
        CHECK(u.find("wind_speed_unit=ms") != std::string::npos && u.find("timeformat=unixtime") != std::string::npos, "units");
        for (const char* v : {"wind_speed_10m", "wind_direction_10m", "wind_speed_80m", "wind_speed_120m", "wind_speed_180m", "wind_direction_180m", "wind_speed_500hPa", "geopotential_height_10hPa"})
            CHECK(u.find(v) != std::string::npos, "variable %s", v);
        CHECK(u.find("start_hour=2026-12-21T06:00&end_hour=2026-12-21T15:00") != std::string::npos, "hours: %s", u.substr(u.find("start_hour")).c_str());
        CHECK(openMeteoMultiUrl({{1, 2}}, 1797843600, 6, "http://127.0.0.1:9").compare(0, 18, "http://127.0.0.1:9") == 0, "base");
    }
    // ---- the saved answer: 2 points, 4 hours, GFS + ECMWF IFS + ICON + best match
    const std::string sample = readFile(dataDir() + "openmeteo_multi_sample.json");
    CHECK(sample.size() > 10000, "sample size %zu", sample.size());
    {
        std::vector<ForecastWinds> pm; ForecastWinds ng; std::string err;
        const bool ok = parseOpenMeteoMulti(sample, pm, ng, err);
        CHECK(ok && pm.size() == 3, "parse %d, %zu models '%s'", (int)ok, pm.size(), err.c_str());
        const char* want[3] = {"GFS", "ECMWF IFS", "ICON"};
        for (size_t m = 0; m < pm.size() && m < 3; m++) {
            CHECK(pm[m].source == want[m], "model %zu is '%s'", m, pm[m].source.c_str());
            CHECK(pm[m].cols.size() == 2, "%s: %zu columns", want[m], pm[m].cols.size());
            for (const auto& c : pm[m].cols) {
                CHECK(c.times.size() == 4 && c.levels.size() == 4 && c.times[0] == 1797843600, "%s: %zu times", want[m], c.times.size());
                // the 0.25 degree IFS has only these 14 pressure levels (10..1000 hPa); GFS has 28, ICON 19
                const size_t minLevels = m == 1 ? 14 : 15;
                for (const auto& L : c.levels) {
                    CHECK(L.size() >= minLevels && increasing(L), "%s: %zu levels, increasing %d", want[m], L.size(), (int)increasing(L));
                    for (const auto& l : L) CHECK(std::hypot(l.ve, l.vn) < 150 && l.sig == 0, "%s: wind %g %g sig %g", want[m], l.ve, l.vn, l.sig);
                }
            }
        }
        // near ground: best match, elevation (190 m at the first point, 163 m at the second) + 10 / 80 / 120 / 180 m
        CHECK(ng.cols.size() == 2, "near-ground columns %zu", ng.cols.size());
        const double elev[2] = {190, 163};
        for (size_t k = 0; k < ng.cols.size() && k < 2; k++) {
            const auto& c = ng.cols[k];
            for (const auto& L : c.levels) {
                CHECK(L.size() == 4, "near-ground levels %zu", L.size());
                if (L.size() != 4) continue;
                const double d[4] = {10, 80, 120, 180};
                for (int i = 0; i < 4; i++) CHECK(std::fabs(L[i].zM - (elev[k] + d[i])) < 0.5, "near-ground z %.1f, want %.1f", L[i].zM, elev[k] + d[i]);
                CHECK(std::hypot(L[0].ve, L[0].vn) < 40 && std::hypot(L[3].ve, L[3].vn) < 40, "near-ground winds");
            }
        }
        // GFS and ECMWF have no 180 m wind in the sample; the best match has all four, so the near-ground levels come from it
        // combined: ground levels in, sig set, the models joined
        const ForecastWinds C = combineModels(pm, &ng);
        CHECK(C.source == "GFS + ECMWF IFS + ICON", "source '%s'", C.source.c_str());
        CHECK(C.cols.size() == 2 && C.cols[0].levels.size() == 4, "combined shape");
        if (C.cols.size() == 2 && !C.cols[0].levels.empty()) {
            const auto& L = C.cols[0].levels[0];
            CHECK(increasing(L) && L.size() >= 15, "combined levels %zu", L.size());
            CHECK(std::fabs(L[0].zM - 200) < 0.5 && std::fabs(L[0].sig - 1.5) < 1e-9, "lowest level %.1f sig %.2f", L[0].zM, L[0].sig);
            int ng4 = 0;
            for (const auto& l : L) if (std::fabs(l.sig - 1.5) < 1e-9) ng4++;
            CHECK(ng4 == 4, "near-ground levels in the combination: %d", ng4);
            for (const auto& l : L) CHECK(l.sig >= 1.0 && l.sig < 15, "sig %g at %g m", l.sig, l.zM);
            double ve, vn, sg = -1;
            CHECK(C.at(54.75, 25.25, 5000, 1797843600 + 1800, ve, vn, &sg) && sg >= 1.0 && sg < 15, "at() gives sig %g", sg);
        }
    }
    // a model that answered with nulls is skipped, the others kept
    {
        std::vector<ForecastWinds> pm; ForecastWinds ng; std::string err;
        const bool ok = parseOpenMeteoMulti(nullModel(sample, "_ecmwf_ifs025"), pm, ng, err);
        CHECK(ok && pm.size() == 2 && pm[0].source == "GFS" && pm[1].source == "ICON", "ECMWF nulled: %d, %zu models", (int)ok, pm.size());
        CHECK(ng.cols.size() == 2, "near ground kept");
        CHECK(!parseOpenMeteoMulti(nullModel(nullModel(nullModel(sample, "_ecmwf_ifs025"), "_gfs_seamless"), "_icon_seamless"), pm, ng, err) && !err.empty(), "all models null: err '%s'", err.c_str());
        // nulls at some levels only: 180 m is null for GFS and ECMWF in the sample, so the best match is the only source of it
        std::vector<ForecastWinds> pm2; ForecastWinds ng2;
        CHECK(parseOpenMeteoMulti(nullModel(sample, "_best_match"), pm2, ng2, err) && pm2.size() == 3 && ng2.empty(), "best match nulled: no near-ground, models kept");
        {   // an impossible elevation drops that point (190 m at the first one becomes 1e9)
            std::string bad = sample;
            const size_t at = bad.find("\"elevation\":190.0");
            CHECK(at != std::string::npos, "sample has the 190 m elevation");
            if (at != std::string::npos) {
                bad.replace(at, 17, "\"elevation\":1e9");
                std::vector<ForecastWinds> pm3; ForecastWinds ng3;
                CHECK(parseOpenMeteoMulti(bad, pm3, ng3, err) && pm3.size() == 3 && pm3[0].cols.size() == 1 && ng3.cols.size() == 1, "an elevation of 1e9 m drops the point (%zu columns)", pm3.empty() ? 0 : pm3[0].cols.size());
            }
        }
        CHECK(!parseOpenMeteoMulti("<html>busy</html>", pm, ng, err) && err.find("not JSON") != std::string::npos, "HTML: '%s'", err.c_str());
        CHECK(!parseOpenMeteoMulti("{\"error\":true,\"reason\":\"Too many requests\"}", pm, ng, err) && err.find("Too many") != std::string::npos, "error object: '%s'", err.c_str());
    }
    // ---- combining
    {
        const ForecastWinds C = combineModels({flat("A", 10, 0), flat("B", 14, 0)}, nullptr);
        CHECK(C.source == "A + B" && C.cols.size() == 1 && C.cols[0].levels.size() == 2, "combined A + B");
        bool all = true;
        for (const auto& L : C.cols[0].levels) for (const auto& l : L) if (std::fabs(l.ve - 12) > 1e-9 || std::fabs(l.vn) > 1e-9 || std::fabs(l.sig - 1.4142) > 0.01) all = false;
        CHECK(all, "mean 12, sig 1.414 at every level");
        const ForecastWinds S = combineModels({flat("A", 10, 0)}, nullptr);
        CHECK(!S.cols.empty() && std::fabs(S.cols[0].levels[0][3].sig - 2.5) < 1e-9, "one model: sig 2.5");
        const ForecastWinds I = combineModels({flat("A", 10, 3), flat("B", 10, 3), flat("C", 10, 3)}, nullptr);
        CHECK(!I.cols.empty() && std::fabs(I.cols[0].levels[0][3].sig - 1.0) < 1e-9, "identical models: the floor, 1.0");
        const ForecastWinds P = combineModels({flat("A", 10, 0), flat("B", 14, 0)}, nullptr, 3.0, 9.0, 1.5);
        CHECK(std::fabs(P.cols[0].levels[0][3].sig - 3.0) < 1e-9, "own floor");
        CHECK(combineModels({}, nullptr).empty(), "no models, no forecast");
        // near-ground levels replace the levels below them and carry their own sigma
        ForecastWinds ng; ng.source = "ng";
        ForecastWinds::Column g; g.lat = 54.75; g.lon = 25.25; g.times = {1.7e9};
        std::vector<ForecastWinds::Level> L;
        const double dz[4] = {10, 80, 120, 180};
        for (int i = 0; i < 4; i++) { ForecastWinds::Level l; l.zM = 1500 + dz[i]; l.ve = 3 + i; l.vn = 1; L.push_back(l); }
        g.levels = {L}; ng.cols.push_back(g);
        const ForecastWinds N = combineModels({flat("A", 10, 0), flat("B", 14, 0)}, &ng, 1.0, 2.5, 1.7);
        const auto& NL = N.cols[0].levels[0];
        CHECK(increasing(NL), "near-ground combined increasing");
        CHECK(std::fabs(NL[0].zM - 1510) < 1e-6 && std::fabs(NL[0].sig - 1.7) < 1e-9 && std::fabs(NL[0].ve - 3) < 1e-6, "lowest near-ground level z %.0f sig %.2f ve %.2f", NL[0].zM, NL[0].sig, NL[0].ve);
        bool under = false;
        for (const auto& l : NL) if (l.zM <= 1680 && l.sig != 1.7) under = true;
        CHECK(!under, "no pressure level inside the near-ground span");
        CHECK(std::fabs(NL[4].zM - 2000) < 1e-6 && std::fabs(NL[4].ve - 12) < 1e-6, "the next level above is the model's: %.0f %.1f", NL[4].zM, NL[4].ve);
        // at(): the old call and the new one agree; an unknown sigma stays 0
        double e1, n1, e2, n2, s = -1;
        CHECK(C.at(54.75, 25.25, 4321, 1.7e9 + 100, e1, n1) && C.at(54.75, 25.25, 4321, 1.7e9 + 100, e2, n2, &s) && e1 == e2 && n1 == n2 && s > 0, "at() forms agree, sig %g", s);
        const ForecastWinds A = flat("A", 10, 0);
        CHECK(A.at(54.75, 25.25, 4321, 1.7e9, e1, n1, &s) && s == 0, "unknown sigma is 0");
    }
    // ---- the level error drives the landing ellipse: heard only on the way down, a forecast of the true wind with sig 1.0 or 4.0
    {
        const double kD = 3.14159265358979323846 / 180, kR = 6371000.0, lat0 = 47.0, lon0 = 8.0, we = 6.0, wn = 2.0;
        SondeLandTracker tr;
        double e = 0, n = 0, h = 12000, t = 1.7e9;
        while (h > 0) {
            const double K = 5.0, v = K * std::sqrt(isaDensity(0) / isaDensity(h));
            e += we * 5; n += wn * 5; h -= v * 5; t += 5;
            tr.addFix(t, lat0 + n / kR / kD, lon0 + e / (kR * std::cos(lat0 * kD)) / kD, h > 0 ? h : 0, isaTempK(h) - 273.15);
            if (h < 1500) break;   // ends 1.5 km up
        }
        // the sigma is set on the levels: the same wind, the model error 1.0 or 4.0
        auto wind = [&](double sig) {
            ForecastWinds F = flat("x", we, wn, lat0, lon0);
            for (auto& L : F.cols[0].levels) for (auto& l : L) l.sig = sig;
            F.cols[0].times = {1.6e9, 1.8e9};
            return F;
        };
        const ForecastWinds f1 = wind(1.0), f4 = wind(4.0);
        SondePredictOpts o; o.members = 200; o.useTerrain = false; o.groundM = 0;
        SondePredictEnv e1, e4; e1.forecast = &f1; e4.forecast = &f4;
        const SondePrediction p1 = tr.predict(o, e1), p4 = tr.predict(o, e4);
        printf("level sigma: r95 %.0f m with 1.0, %.0f m with 4.0\n", p1.r95M, p4.r95M);
        CHECK(p1.valid && p4.valid && p1.hasSpread && p4.hasSpread && p1.usedForecast, "predictions valid");
        CHECK(p1.r95M > 0 && p1.r95M < p4.r95M, "smaller level error, smaller area: %.0f vs %.0f", p1.r95M, p4.r95M);
        // a level without sigma uses forecastSigmaMs
        ForecastWinds f0 = wind(0.0);
        SondePredictEnv e0; e0.forecast = &f0;
        SondePredictOpts o1 = o; o1.forecastSigmaMs = 4.0;
        const SondePrediction p0 = tr.predict(o1, e0);
        CHECK(std::fabs(p0.r95M - p4.r95M) < 1e-6, "no sigma on the levels: forecastSigmaMs (%.0f vs %.0f)", p0.r95M, p4.r95M);
    }
    // ---- the fetcher reads its cache files (no network): Open-Meteo, then NOAA
    {
        namespace fs = std::filesystem;
        const fs::path dir = fs::temp_directory_path() / ("onair_wx_models_test_" + std::to_string((long long)std::filesystem::file_size(dataDir() + "openmeteo_multi_sample.json")));
        std::error_code ec;
        fs::remove_all(dir, ec); fs::create_directories(dir, ec);
        const std::vector<std::pair<double, double>> pts = {{54.75, 25.25}, {54.5, 25.0}}, pn = {{54.5, 25.5}};
        const double T = 1797843600;
        {
            SondeWindFetcher f; f.cacheDir = dir.string(); f.base = "http://127.0.0.1:9"; f.nomadsBase = "http://127.0.0.1:9";
            std::ofstream(dir / (SondeWindFetcher::cacheKey(pts, T) + "_multi.json"), std::ios::binary) << sample;
            ForecastWinds w;
            CHECK(f.request(pts, T, 0) && f.get(pts, T, w) && w.source == "GFS + ECMWF IFS + ICON" && w.cols.size() == 2, "cached Open-Meteo answer: '%s'", w.source.c_str());
            CHECK(f.status().find("Open-Meteo") != std::string::npos && f.status().find("cached") != std::string::npos, "status '%s'", f.status().c_str());
        }
        {
            SondeWindFetcher f; f.cacheDir = dir.string(); f.base = "http://127.0.0.1:9"; f.nomadsBase = "http://127.0.0.1:9";
            const std::string g = readFile(dataDir() + "nomads_gfs_sample.grib2");
            std::ofstream(dir / (SondeWindFetcher::cacheKey(pn, T) + "_noaa.grib2"), std::ios::binary) << g;
            ForecastWinds w;
            CHECK(f.request(pn, T, 0) && f.get(pn, T, w) && w.source == "NOAA GFS" && w.cols.size() == 1, "cached NOAA answer: '%s'", w.source.c_str());
            CHECK(f.status().find("NOAA") != std::string::npos && f.status().find("cached") != std::string::npos, "status '%s'", f.status().c_str());
        }
        fs::remove_all(dir, ec);
    }
    return testSummary("sonde_wx_models");
}
