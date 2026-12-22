// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Self-calibration of the landing spread: see sonde_calib.h.
#include "dect2/sonde/sonde_calib.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace dect2 {

constexpr double SondeCalib::kBands[6];

namespace {
const size_t kMaxSerials = 40, kMaxFlights = 100;
const int kMinFlights = 5;

double distM(double la1, double lo1, double la2, double lo2) {
    const double r = 3.14159265358979 / 180, a = std::sin((la2 - la1) * r / 2), b = std::sin((lo2 - lo1) * r / 2);
    const double h = a * a + std::cos(la1 * r) * std::cos(la2 * r) * b * b;
    return 6371000.0 * 2 * std::atan2(std::sqrt(h), std::sqrt(std::max(0.0, 1 - h)));
}
double median(std::vector<double> v) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
}  // namespace

int SondeCalib::bandFor(double aglM) {
    for (int i = 5; i >= 0; i--)
        if (kBands[i] >= aglM) return kBands[i] - aglM <= 400 ? i : -1;
    return -1;
}

void SondeCalib::note(const std::string& serial, double aglM, const SondePrediction& p) {
    if (serial.empty() || !p.valid || !p.hasSpread || !(p.r50M > 0)) return;
    const int b = bandFor(aglM);
    if (b < 0) return;
    Pending* e = nullptr;
    for (auto& x : pending_) if (x.serial == serial) { e = &x; break; }
    if (!e) {
        pending_.emplace_back();
        pending_.back().serial = serial;
        e = &pending_.back();
        while (pending_.size() > kMaxSerials) pending_.pop_front();
        e = &pending_.back();
    }
    if (e->scored || e->p[b].has) return;
    Pred& q = e->p[b];
    q.has = true; q.lat = p.lat; q.lon = p.lon; q.r50 = p.r50M; q.r95 = p.r95M;
}

bool SondeCalib::landed(const std::string& serial, double lat, double lon, double aglM, double vzMs, double stillS) {
    if (!((aglM < 150 && vzMs > -2) || stillS >= 60)) return false;
    Pending* e = nullptr;
    for (auto& x : pending_) if (x.serial == serial) { e = &x; break; }
    if (!e || e->scored) return false;
    Flight f;
    bool any = false;
    for (int b = 0; b < 6; b++) {
        const Pred& q = e->p[b];
        if (!q.has) continue;
        f.has[b] = true;
        f.err[b] = distM(q.lat, q.lon, lat, lon);
        f.r50[b] = q.r50;
        f.in50[b] = f.err[b] <= q.r50;
        f.in95[b] = f.err[b] <= q.r95;
        any = true;
    }
    if (!any) return false;
    e->scored = true;
    flights_.push_back(f);
    while (flights_.size() > kMaxFlights) flights_.pop_front();
    return true;
}

double SondeCalib::spreadFactor(double aglM) const {
    int best = 0;
    for (int i = 1; i < 6; i++) if (std::fabs(kBands[i] - aglM) < std::fabs(kBands[best] - aglM)) best = i;
    std::vector<double> r;
    for (const auto& f : flights_) if (f.has[best] && f.r50[best] > 0) r.push_back(f.err[best] / f.r50[best]);
    if ((int)r.size() < kMinFlights) return 1.0;
    return std::min(3.0, std::max(0.5, median(r)));
}

SondeCalib::BandStat SondeCalib::stat(int band) const {
    BandStat s;
    if (band < 0 || band > 5) return s;
    std::vector<double> e;
    int a = 0, b = 0;
    for (const auto& f : flights_) {
        if (!f.has[band]) continue;
        e.push_back(f.err[band]);
        if (f.in50[band]) a++;
        if (f.in95[band]) b++;
    }
    s.n = (int)e.size();
    if (s.n) { s.medianErrM = median(e); s.in50 = (double)a / s.n; s.in95 = (double)b / s.n; }
    return s;
}

// one flight per line: F, then per band: has err r50 in50 in95
std::string SondeCalib::save() const {
    std::ostringstream o;
    o.precision(9);
    for (const auto& f : flights_) {
        o << 'F';
        for (int b = 0; b < 6; b++) o << ' ' << (f.has[b] ? 1 : 0) << ' ' << f.err[b] << ' ' << f.r50[b] << ' ' << (f.in50[b] ? 1 : 0) << ' ' << (f.in95[b] ? 1 : 0);
        o << '\n';
    }
    return o.str();
}

bool SondeCalib::load(const std::string& text) {
    std::deque<Flight> out;
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        if (line.size() < 2 || line[0] != 'F' || line[1] != ' ') continue;
        std::istringstream l(line.substr(2));
        Flight f;
        bool ok = true;
        for (int b = 0; b < 6 && ok; b++) {
            int has = 0, i50 = 0, i95 = 0;
            double err = 0, r50 = 0;
            if (!(l >> has >> err >> r50 >> i50 >> i95)) { ok = false; break; }
            f.has[b] = has != 0; f.err[b] = err; f.r50[b] = r50; f.in50[b] = i50 != 0; f.in95[b] = i95 != 0;
        }
        if (ok) out.push_back(f);
    }
    while (out.size() > kMaxFlights) out.pop_front();
    if (out.empty()) return false;
    flights_ = std::move(out);
    return true;
}

}  // namespace dect2
