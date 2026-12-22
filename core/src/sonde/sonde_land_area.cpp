// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Landing probability areas and the lost-signal position: see core/include/dect2/sonde/sonde_land_area.h.
#include "dect2/sonde/sonde_land_area.h"
#include <algorithm>
#include <cmath>
#include <map>

namespace dect2 {
namespace sondepred {

namespace {
constexpr double kPi = 3.14159265358979323846, kD = kPi / 180.0, kR = 6371000.0;
// difference of two longitudes in degrees, wrapped into -180..180
double dLon(double lon, double lon0) {
    double d = std::fmod(lon - lon0, 360.0);
    if (d > 180) d -= 360;
    if (d < -180) d += 360;
    return d;
}
double cosLat(double lat) { return std::max(1e-6, std::cos(lat * kD)); }

struct Grid {
    int n = 0;              // cells per side; the field has (n + 1)^2 values plus a zero border
    double x0 = 0, y0 = 0, dx = 0, dy = 0;   // metres of the first node and the step
    std::vector<double> f;  // (n + 3)^2, node (i, j) at f[(j + 1) * (n + 3) + i + 1]; the outer ring is 0
    int w() const { return n + 3; }
};

// Marching squares at threshold thr over the padded field; edges are keyed so segments join into closed rings.
struct Ring { std::vector<std::pair<double, double>> xy; };   // metres, east / north

std::vector<Ring> contour(const Grid& g, double thr) {
    const int W = g.w();
    auto v = [&](int i, int j) { return g.f[(size_t)j * W + i]; };
    // edge key: horizontal edge from node (i, j) to (i + 1, j): 2 * (j * W + i); vertical from (i, j) to (i, j + 1): 2 * (j * W + i) + 1
    struct Seg { long a, b; };
    std::vector<Seg> segs;
    std::map<long, std::vector<int>> at;
    auto edgeKey = [&](int k, int i, int j) -> long {   // k: 0 bottom, 1 right, 2 top, 3 left of the cell with corner (i, j)
        switch (k) {
            case 0: return 2L * (j * W + i);
            case 1: return 2L * (j * W + i + 1) + 1;
            case 2: return 2L * ((j + 1) * W + i);
            default: return 2L * (j * W + i) + 1;
        }
    };
    for (int j = 0; j + 1 < W; j++) {
        for (int i = 0; i + 1 < W; i++) {
            const double c[4] = {v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1)};
            bool in[4];
            for (int k = 0; k < 4; k++) in[k] = c[k] >= thr;
            bool cross[4];
            int nc = 0;
            for (int k = 0; k < 4; k++) { cross[k] = in[k] != in[(k + 1) % 4]; if (cross[k]) nc++; }
            if (nc == 0) continue;
            auto add = [&](int e1, int e2) {
                segs.push_back({edgeKey(e1, i, j), edgeKey(e2, i, j)});
                at[segs.back().a].push_back((int)segs.size() - 1);
                at[segs.back().b].push_back((int)segs.size() - 1);
            };
            if (nc == 2) {
                int e[2], m = 0;
                for (int k = 0; k < 4; k++) if (cross[k]) e[m++] = k;
                add(e[0], e[1]);
            } else {   // 4 crossings (a saddle): the centre decides which corners are cut off
                const bool centreIn = (c[0] + c[1] + c[2] + c[3]) * 0.25 >= thr;
                for (int k = 0; k < 4; k++) if (in[k] != centreIn) add((k + 3) % 4, k);
            }
        }
    }
    // the crossing point of an edge, in metres
    auto point = [&](long key) {
        const int vertical = (int)(key & 1);
        const long id = key >> 1;
        const int i = (int)(id % W), j = (int)(id / W);
        const int i2 = vertical ? i : i + 1, j2 = vertical ? j + 1 : j;
        const double a = v(i, j), b = v(i2, j2);
        const double t = (b == a) ? 0.5 : std::max(0.0, std::min(1.0, (thr - a) / (b - a)));
        const double gi = i + t * (i2 - i) - 1, gj = j + t * (j2 - j) - 1;   // minus the border
        return std::make_pair(g.x0 + gi * g.dx, g.y0 + gj * g.dy);
    };
    std::vector<Ring> rings;
    std::vector<char> used(segs.size(), 0);
    for (size_t s0 = 0; s0 < segs.size(); s0++) {
        if (used[s0]) continue;
        Ring r;
        long cur = segs[s0].a;
        int s = (int)s0;
        for (;;) {
            used[s] = 1;
            r.xy.push_back(point(cur));
            const long next = segs[s].a == cur ? segs[s].b : segs[s].a;
            int ns = -1;
            for (int cand : at[next]) if (!used[cand]) { ns = cand; break; }
            if (ns < 0) { cur = next; break; }
            cur = next;
            s = ns;
        }
        if (r.xy.size() >= 3) { r.xy.push_back(r.xy.front()); rings.push_back(std::move(r)); }
    }
    return rings;
}
}  // namespace

std::vector<LandArea> landingAreas(const std::vector<std::pair<double, double>>& members, const std::vector<double>& levels, int grid) {
    std::vector<LandArea> out;
    const size_t n = members.size();
    if (n < 10) return out;
    grid = std::max(16, std::min(256, grid));
    // local metres around the mean (longitudes continuous around the first member)
    const double lon0 = members[0].second;
    double mLat = 0, mDl = 0;
    for (const auto& m : members) { mLat += m.first; mDl += dLon(m.second, lon0); }
    mLat /= n; mDl /= n;
    const double mLon = lon0 + mDl, ce = kD * kR * cosLat(mLat), cn = kD * kR;
    std::vector<double> x(n), y(n);
    double sx = 0, sy = 0, maxR = 0;
    for (size_t k = 0; k < n; k++) {
        x[k] = (dLon(members[k].second, lon0) - mDl) * ce;
        y[k] = (members[k].first - mLat) * cn;
        sx += x[k] * x[k]; sy += y[k] * y[k];
        maxR = std::max(maxR, std::hypot(x[k], y[k]));
    }
    if (maxR <= 1.0) return out;
    // Silverman's rule in two dimensions: h = sigma * n^(-1/6), at least 15 m
    const double nf = std::pow((double)n, -1.0 / 6.0);
    const double hx = std::max(15.0, std::sqrt(sx / n) * nf), hy = std::max(15.0, std::sqrt(sy / n) * nf);
    double xmin = x[0], xmax = x[0], ymin = y[0], ymax = y[0];
    for (size_t k = 1; k < n; k++) { xmin = std::min(xmin, x[k]); xmax = std::max(xmax, x[k]); ymin = std::min(ymin, y[k]); ymax = std::max(ymax, y[k]); }
    Grid g;
    g.n = grid;
    g.x0 = xmin - 3 * hx; g.y0 = ymin - 3 * hy;
    g.dx = (xmax - xmin + 6 * hx) / grid; g.dy = (ymax - ymin + 6 * hy) / grid;
    // field = sum over members of kx * ky (the kernel is separable)
    const int nodes = grid + 1, W = g.w();
    g.f.assign((size_t)W * W, 0.0);
    {
        std::vector<double> kx((size_t)n * nodes), ky((size_t)n * nodes);
        for (size_t k = 0; k < n; k++) {
            for (int i = 0; i < nodes; i++) {
                const double ex = (g.x0 + i * g.dx - x[k]) / hx, ey = (g.y0 + i * g.dy - y[k]) / hy;
                kx[k * nodes + i] = std::exp(-0.5 * ex * ex);
                ky[k * nodes + i] = std::exp(-0.5 * ey * ey);
            }
        }
        for (size_t k = 0; k < n; k++)
            for (int j = 0; j < nodes; j++) {
                const double b = ky[k * nodes + j];
                if (b < 1e-12) continue;
                double* row = &g.f[(size_t)(j + 1) * W + 1];
                for (int i = 0; i < nodes; i++) row[i] += kx[k * nodes + i] * b;
            }
    }
    // density at the members (at most about 1500 of them, evenly spaced), the same unnormalised kernel
    std::vector<double> dens;
    {
        const size_t step = std::max<size_t>(1, n / 1500);
        for (size_t a = 0; a < n; a += step) {
            double d = 0;
            for (size_t k = 0; k < n; k++) {
                const double ex = (x[a] - x[k]) / hx, ey = (y[a] - y[k]) / hy;
                d += std::exp(-0.5 * (ex * ex + ey * ey));
            }
            dens.push_back(d - 1.0);   // without the member's own kernel (exp(0) = 1): a new landing has no such bonus, so the outlines
                                       // drawn from densities that include it come out too tight
        }
        std::sort(dens.begin(), dens.end());
    }
    for (double p : levels) {
        if (!(p > 0 && p < 1)) continue;
        const size_t qi = std::min(dens.size() - 1, (size_t)std::floor((1.0 - p) * dens.size()));
        const double thr = dens[qi];
        LandArea la;
        la.level = p;
        if (thr > 0) {
            for (const Ring& r : contour(g, thr)) {
                std::vector<std::pair<double, double>> ring;
                ring.reserve(r.xy.size());
                for (const auto& q : r.xy) ring.emplace_back(mLat + q.second / cn, mLon + q.first / ce);
                la.rings.push_back(std::move(ring));
            }
        }
        out.push_back(std::move(la));
    }
    return out;
}

bool insideArea(const LandArea& a, double lat, double lon) {
    bool in = false;
    for (const auto& r : a.rings) {
        if (r.size() < 3) continue;
        const double l0 = r[0].second;
        const double px = dLon(lon, l0), py = lat;
        for (size_t i = 0, j = r.size() - 1; i < r.size(); j = i++) {
            const double xi = dLon(r[i].second, l0), yi = r[i].first, xj = dLon(r[j].second, l0), yj = r[j].first;
            if ((yi > py) != (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi) + xi) in = !in;
        }
    }
    return in;
}

NowEstimate estimateNow(const std::vector<PathPoint>& path, double unixNow) {
    NowEstimate e;
    if (path.empty()) return e;
    e.ok = true;
    const PathPoint& last = path.back();
    e.secondsToLanding = last.unixT - unixNow;
    PathPoint r = path.front();
    if (unixNow >= last.unixT) {
        r = last;
        e.landed = true;
    } else if (unixNow > path.front().unixT) {
        for (size_t i = 1; i < path.size(); i++) {
            if (unixNow > path[i].unixT) continue;
            const PathPoint &a = path[i - 1], &b = path[i];
            const double dt = b.unixT - a.unixT, u = dt > 0 ? (unixNow - a.unixT) / dt : 1.0;
            r.lat = a.lat + u * (b.lat - a.lat);
            r.lon = a.lon + u * dLon(b.lon, a.lon);
            r.altM = a.altM + u * (b.altM - a.altM);
            break;
        }
    }
    e.lat = r.lat; e.lon = r.lon; e.altM = r.altM;
    return e;
}

}  // namespace sondepred
}  // namespace dect2
