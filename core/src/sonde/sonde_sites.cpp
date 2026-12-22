// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radiosonde launch sites: see sonde_sites.h.
#include "dect2/sonde/sonde_sites.h"
#include "dect2/sonde/sonde_predict.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace dect2 {

namespace {
double km(double la1, double lo1, double la2, double lo2) {
    const double r = 3.14159265358979 / 180, a = std::sin((la2 - la1) * r / 2), b = std::sin((lo2 - lo1) * r / 2);
    const double h = a * a + std::cos(la1 * r) * std::cos(la2 * r) * b * b;
    return 6371.0 * 2 * std::atan2(std::sqrt(h), std::sqrt(1 - h));
}
// Time (unix s) at which the track, from index i0 to i1 (inclusive), first crosses h going up (dir > 0) or down (dir < 0); false when it does not.
bool crossT(const std::vector<SondeTrackPoint>& tr, size_t i0, size_t i1, double h, int dir, double& t) {
    for (size_t i = i0 + 1; i <= i1; i++) {
        const double a = tr[i - 1].altM, b = tr[i].altM;
        if (dir > 0 ? (a < h && b >= h) : (a > h && b <= h)) {
            const double u = (b != a) ? (h - a) / (b - a) : 0;
            t = tr[i - 1].unixT + u * ((double)tr[i].unixT - (double)tr[i - 1].unixT);
            return true;
        }
    }
    return false;
}

void keepLast(std::vector<float>& v, float x) { v.push_back(x); if (v.size() > 80) v.erase(v.begin()); }
}  // namespace

void SondeSites::update(const std::vector<SondeInfo>& v, int64_t utc) {
    for (const SondeInfo& s : v) {
        if (s.serial.empty() || !s.trackIncluded || s.track.size() < 2) continue;
        Seen& w = seen_[s.serial];
        if (!w.launch) {
            w.launch = true;
            const SondeTrackPoint& f = s.track.front();
            // a launch: the first fix low, and the next points higher (climbing)
            if (f.altM < kLaunchMaxM && s.track[std::min<size_t>(s.track.size() - 1, 5)].altM > f.altM + 20) {
                int best = -1; double bd = 1e9;
                for (size_t i = 0; i < sites_.size(); i++) { const double d = km(sites_[i].lat, sites_[i].lon, f.lat, f.lon); if (d < bd) { bd = d; best = (int)i; } }
                if (best < 0 || bd > kSiteKm) {
                    SondeSite n; n.id = nextId_++; n.name = "Site " + std::to_string(n.id); n.lat = f.lat; n.lon = f.lon;
                    if (known_) if (const SondeSiteRef* k = known_->nearest(f.lat, f.lon, KnownSondeSites::kNameKm)) n.name = k->name;
                    sites_.push_back(n); best = (int)sites_.size() - 1;
                }
                SondeSite& st = sites_[(size_t)best];
                st.lat = (st.lat * st.launches + f.lat) / (st.launches + 1);
                st.lon = (st.lon * st.launches + f.lon) / (st.launches + 1);
                st.launches++; st.lastUtc = utc;
                st.launchTimes.push_back(utc); if (st.launchTimes.size() > 80) st.launchTimes.erase(st.launchTimes.begin());
                w.site = st.id;
                dirty_ = true;
            }
        }
        // a burst (the highest point, then 150 m lower): its height, the fall rate (3000..1000 m) and the climb rate (1..10 km), once per sonde
        if (w.site > 0 && !w.burstSeen) {
            size_t top = 0;
            for (size_t i = 0; i < s.track.size(); i++) if (s.track[i].altM > s.track[top].altM) top = i;
            if (top > 0 && s.track.back().altM <= s.track[top].altM - 150) {
                w.burstSeen = true;
                for (auto& st : sites_) if (st.id == w.site) {
                    keepLast(st.burstsM, s.track[top].altM);
                    const bool timed = s.track.front().unixT != 0 && s.track.back().unixT != 0;
                    double t1, t2;
                    if (timed && s.track[top].altM > 10000 && crossT(s.track, 0, top, 1000, 1, t1) && crossT(s.track, 0, top, 10000, 1, t2) && t2 > t1)
                        keepLast(st.climbMs, (float)(9000.0 / (t2 - t1)));
                    dirty_ = true;
                }
            }
        }
        // the fall rate (3000..1000 m) waits until the descent has crossed 1000 m (the burst is seen 150 m below the top, long before that);
        // a sonde not heard for 2 minutes without getting there gives none
        if (w.site > 0 && w.burstSeen && !w.fallSeen) {
            size_t top = 0;
            for (size_t i = 0; i < s.track.size(); i++) if (s.track[i].altM > s.track[top].altM) top = i;
            double t1, t2;
            const bool timed = s.track.front().unixT != 0 && s.track.back().unixT != 0;
            if (timed && crossT(s.track, top, s.track.size() - 1, 3000, -1, t1) && crossT(s.track, top, s.track.size() - 1, 1000, -1, t2) && t2 > t1) {
                w.fallSeen = true;
                for (auto& st : sites_) if (st.id == w.site) {
                    keepLast(st.fallK, (float)(2000.0 / (t2 - t1) * std::sqrt(sondepred::isaDensity(2000) / sondepred::isaDensity(0))));
                    dirty_ = true;
                }
            } else if (!s.active && s.lastHeardS > 120) w.fallSeen = true;
        }
        // a landing: came down after a burst (highest point more than 1000 m above the last), heard below 1500 m, not heard for 2 minutes
        if (w.site > 0 && !w.landed && !s.active && s.lastHeardS > 120) {
            float top = 0;
            for (const auto& p : s.track) top = std::max(top, p.altM);
            const SondeTrackPoint& l = s.track.back();
            if (top - l.altM > 1000 && l.altM < 1500) {
                for (auto& st : sites_) if (st.id == w.site) { st.landings.push_back({l.lat, l.lon}); if (st.landings.size() > 2000) st.landings.erase(st.landings.begin()); }
                w.landed = true;
                dirty_ = true;
            }
        }
    }
    if (seen_.size() > 5000) seen_.clear();
}

int SondeSites::setKnown(const KnownSondeSites* known) {
    known_ = known;
    int n = 0;
    if (!known) return 0;
    for (auto& s : sites_) {
        if (!placeholderName(s)) continue;
        if (const SondeSiteRef* k = known->nearest(s.lat, s.lon, KnownSondeSites::kNameKm)) { s.name = k->name; n++; dirty_ = true; }
    }
    return n;
}

void SondeSites::rename(int id, const std::string& name) { for (auto& s : sites_) if (s.id == id && !name.empty()) { s.name = name; dirty_ = true; } }

std::string SondeSites::serialize() const {
    std::ostringstream o;
    o.precision(7);
    for (const auto& s : sites_) {
        std::string n = s.name; for (char& c : n) if (c == '\t' || c == '\n') c = ' ';
        o << "S\t" << s.id << '\t' << n << '\t' << s.lat << '\t' << s.lon << '\t' << s.launches << '\t' << s.lastUtc << '\n';
        for (int64_t t : s.launchTimes) o << "T\t" << s.id << '\t' << t << '\n';
        for (const auto& l : s.landings) o << "L\t" << s.id << '\t' << l.first << '\t' << l.second << '\n';
        for (float v : s.burstsM) o << "B\t" << s.id << '\t' << v << '\n';
        for (float v : s.fallK) o << "F\t" << s.id << '\t' << v << '\n';
        for (float v : s.climbMs) o << "C\t" << s.id << '\t' << v << '\n';
    }
    return o.str();
}

void SondeSites::parse(const std::string& text) {
    sites_.clear();
    std::stringstream ss(text);
    std::string l;
    while (std::getline(ss, l)) {
        std::vector<std::string> f;
        std::stringstream ls(l);
        std::string x;
        while (std::getline(ls, x, '\t')) f.push_back(x);
        if (f.size() >= 7 && f[0] == "S") {
            SondeSite s; s.id = std::atoi(f[1].c_str()); s.name = f[2]; s.lat = std::atof(f[3].c_str()); s.lon = std::atof(f[4].c_str()); s.launches = std::atoi(f[5].c_str()); s.lastUtc = std::atoll(f[6].c_str());
            if (s.id > 0) { sites_.push_back(s); nextId_ = std::max(nextId_, s.id + 1); }
        } else if (f.size() >= 3 && f[0] == "T") {
            const int id = std::atoi(f[1].c_str());
            for (auto& s : sites_) if (s.id == id) s.launchTimes.push_back(std::atoll(f[2].c_str()));
        } else if (f.size() >= 4 && f[0] == "L") {
            const int id = std::atoi(f[1].c_str());
            for (auto& s : sites_) if (s.id == id) s.landings.push_back({(float)std::atof(f[2].c_str()), (float)std::atof(f[3].c_str())});
        } else if (f.size() >= 3 && (f[0] == "B" || f[0] == "F" || f[0] == "C")) {
            const int id = std::atoi(f[1].c_str());
            const double dv = std::atof(f[2].c_str());   // atof reads "nan" and "inf": only plausible values go in, the last 80 stay
            const bool B = f[0] == "B", F = f[0] == "F";
            const double lo = B ? 3000 : F ? 1 : 1, hi = B ? 45000 : F ? 15 : 12;
            if (!std::isfinite(dv) || dv < lo || dv > hi) continue;
            for (auto& s : sites_) if (s.id == id) keepLast(B ? s.burstsM : F ? s.fallK : s.climbMs, (float)dv);
        }
    }
    dirty_ = false;
}

}  // namespace dect2
