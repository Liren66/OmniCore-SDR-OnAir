// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "atsc3_demap.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>

namespace dect2 {
namespace atsc3 {
namespace {

constexpr float kLimit = 20.f;
constexpr int kGrid = 32;   // for 2D: about two layers per cell on average at 256QAM

struct P { double a, b; };   // a point of a set (or its mirror image)

// whether point i is the nearest of the set somewhere in the rectangle: the rectangle cut by the half-plane of every other point
bool nearestSomewhere(const std::vector<P>& s, const std::vector<int>& keep, int i, double x0, double x1, double y0, double y1) {
    std::vector<P> poly = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, out;
    for (int j : keep) {
        if (j == i) continue;
        const double A = 2 * (s[j].a - s[i].a), B = 2 * (s[j].b - s[i].b), C = s[i].a * s[i].a + s[i].b * s[i].b - s[j].a * s[j].a - s[j].b * s[j].b;
        out.clear();
        for (size_t k = 0, n = poly.size(); k < n; k++) {
            const P p = poly[k], q = poly[(k + 1) % n];
            const double fp = A * p.a + B * p.b + C - 1e-6, fq = A * q.a + B * q.b + C - 1e-6;
            if (fp <= 0) out.push_back(p);
            if ((fp <= 0) != (fq <= 0)) { const double t = fp / (fp - fq); out.push_back({p.a + t * (q.a - p.a), p.b + t * (q.b - p.b)}); }
        }
        poly.swap(out);
        if (poly.empty()) return false;
    }
    return true;
}

void candidates(const std::vector<P>& s, double x0, double x1, double y0, double y1, std::vector<int>& cand) {
    double worst = 1e300;   // some point of the set is at most this far from anywhere in the rectangle
    for (const P& p : s) {
        const double dx = std::max(std::fabs(x0 - p.a), std::fabs(x1 - p.a)), dy = std::max(std::fabs(y0 - p.b), std::fabs(y1 - p.b));
        worst = std::min(worst, dx * dx + dy * dy);
    }
    std::vector<int> keep;
    for (int i = 0; i < (int)s.size(); i++) {
        const double dx = std::max({x0 - s[i].a, s[i].a - x1, 0.0}), dy = std::max({y0 - s[i].b, s[i].b - y1, 0.0});
        if (dx * dx + dy * dy > worst + 1e-6) continue;
        bool twice = false;
        for (int j : keep) twice = twice || (s[j].a == s[i].a && s[j].b == s[i].b);
        if (!twice) keep.push_back(i);
    }
    cand.clear();
    for (int i : keep) if (nearestSomewhere(s, keep, i, x0, x1, y0, y1)) cand.push_back(i);
}

// Lanes: the 0 side holds bits 2 .. eta-1 and twice the best point, the 1 side bits 2 .. eta-1, then the best point mirrored across the real
// axis (label bit 0 says that the imaginary part is negative) and across the imaginary axis (bit 1). 1 side minus 0 side gives all eta soft bits.
void buildPlanes(DemapTable& t, const std::vector<cf32>& points) {
    const int eta = t.eta, B = 1 << (eta - 2), W = eta <= 4 ? 4 : 8;
    std::vector<P> q((size_t)B), re((size_t)B), im((size_t)B);
    double top = 0;
    for (int i = 0; i < B; i++) {
        q[(size_t)i] = {points[(size_t)i].real(), points[(size_t)i].imag()};
        re[(size_t)i] = {q[(size_t)i].a, -q[(size_t)i].b};
        im[(size_t)i] = {-q[(size_t)i].a, q[(size_t)i].b};
        top = std::max({top, q[(size_t)i].a, q[(size_t)i].b});
    }
    std::vector<std::vector<P>> set((size_t)(2 * eta));   // lane l of the 0 side, then lane l of the 1 side
    for (int l = 0; l < eta; l++) {
        if (l < eta - 2) {
            for (int i = 0; i < B; i++) set[(size_t)(((i >> (eta - 3 - l)) & 1) * eta + l)].push_back(q[(size_t)i]);
        } else {
            set[(size_t)l] = q;
            set[(size_t)(eta + l)] = l == eta - 2 ? re : im;
        }
    }
    t.grid = B == 1 ? 1 : kGrid;
    const double h = (top + 0.25) / t.grid;
    t.scale = (float)(1.0 / h);
    std::vector<int> cand[16];
    t.start.assign(1, 0);
    for (int iy = 0; iy < t.grid; iy++)
        for (int ix = 0; ix < t.grid; ix++) {
            // the folded cell is never negative; the last cell of a row or column takes everything beyond; a little wider than the lookup's rounding
            const double x0 = std::max(0.0, ix * h - 1e-5), x1 = ix == t.grid - 1 ? 1000.0 : (ix + 1) * h + 1e-5;
            const double y0 = std::max(0.0, iy * h - 1e-5), y1 = iy == t.grid - 1 ? 1000.0 : (iy + 1) * h + 1e-5;
            size_t depth = 1;
            for (int l = 0; l < 2 * eta; l++) { candidates(set[(size_t)l], x0, x1, y0, y1, cand[l]); depth = std::max(depth, cand[l].size()); }
            for (size_t d = 0; d < depth; d++)
                for (int side = 0; side < 2; side++) {
                    const size_t at = t.layers.size();
                    t.layers.resize(at + (size_t)(3 * W), 0.f);
                    for (int l = 0; l < W; l++) {
                        const int n = side * eta + (l < eta ? l : 0);   // unused lanes repeat lane 0
                        const P p = set[(size_t)n][(size_t)cand[n][std::min(d, cand[n].size() - 1)]];
                        t.layers[at + (size_t)l] = (float)(p.a * p.a + p.b * p.b);
                        t.layers[at + (size_t)(W + l)] = (float)(2 * p.a);
                        t.layers[at + (size_t)(2 * W + l)] = (float)(2 * p.b);
                    }
                }
            t.start.push_back(t.start.back() + (uint32_t)depth);
        }
    t.layers.shrink_to_fit();
}

void buildAxis(DemapTable::Axis& ax, const std::vector<float>& level) {
    const int L = (int)level.size();
    int half = 0;
    while ((1 << half) < L) half++;
    // the thresholds: halfway between neighbouring levels of the same value of a bit
    std::vector<std::vector<float>> set((size_t)(2 * half));
    for (int hl = 0; hl < L; hl++)
        for (int i = 0; i < half; i++) set[(size_t)(2 * i + ((hl >> (half - 1 - i)) & 1))].push_back(level[(size_t)hl]);
    std::vector<float> bp;
    for (auto& s : set) {
        std::sort(s.begin(), s.end());
        for (size_t i = 1; i < s.size(); i++) bp.push_back(0.5f * (s[i - 1] + s[i]));
    }
    std::sort(bp.begin(), bp.end());
    bp.erase(std::unique(bp.begin(), bp.end()), bp.end());
    const int n = (int)bp.size(), steps = 2048;
    ax.lo = bp.front();
    ax.scale = (float)steps / (bp.back() - bp.front());
    ax.first.resize((size_t)steps);
    for (int i = 0; i < steps; i++) ax.first[(size_t)i] = (int)(std::lower_bound(bp.begin(), bp.end(), ax.lo + (float)i / ax.scale) - bp.begin());
    ax.line.assign((size_t)(n + 1) * 16, 0.f);
    for (int r = 0; r <= n; r++) {
        const float z = r == 0 ? bp.front() - 1.f : r == n ? bp.back() + 1.f : 0.5f * (bp[(size_t)(r - 1)] + bp[(size_t)r]);
        for (int i = 0; i < half; i++) {
            float a[2];
            for (int v = 0; v < 2; v++) {
                const std::vector<float>& s = set[(size_t)(2 * i + v)];
                a[v] = s[0];
                for (float c : s) if (std::fabs(z - c) < std::fabs(z - a[v])) a[v] = c;
            }
            ax.line[(size_t)r * 16 + (size_t)i] = -2.f * (a[1] - a[0]);
            ax.line[(size_t)r * 16 + 8 + (size_t)i] = (a[1] - a[0]) * (a[1] + a[0]);
        }
    }
    ax.bp = std::move(bp);
}

typedef float V4 __attribute__((vector_size(16)));
DECT2_SIMD_BODY void load(V4& v, const float* p) { std::memcpy(&v, p, sizeof v); }

// r = r * gain, limited, into out (four floats); NaN becomes a finite value
DECT2_SIMD_BODY void finishLanes(V4 r, float gain, float* out) {
    r = r * gain;
    const V4 hi = V4{} + kLimit, lo = V4{} - kLimit;
    r = r < hi ? r : hi;
    r = r > lo ? r : lo;
    std::memcpy(out, &r, sizeof r);
}

template <int ETA>
DECT2_SIMD_BODY void planesBody(const DemapTable& t, const cf32* cells, int nc, float invNv, const float* w, const int* perm, float* llr) {
    constexpr int W = ETA <= 4 ? 4 : 8, NV = W / 4;
    const uint32_t* start = t.start.data();
    const float* layers = t.layers.data();
    const float scale = t.scale, last = (float)(t.grid - 1);
    const int grid = t.grid;
    for (int s = 0; s < nc; s++) {
        const float re = cells[s].real(), im = cells[s].imag();
        const float x = std::fabs(re), y = std::fabs(im);
        const float fx = x * scale, fy = y * scale;
        const int cell = (fy < last ? (int)fy : grid - 1) * grid + (fx < last ? (int)fx : grid - 1);
        const float* p = layers + (size_t)start[cell] * (6 * W);
        const float* end = layers + (size_t)start[cell + 1] * (6 * W);
        V4 zero[NV], one[NV];
        for (int v = 0; v < NV; v++) zero[v] = one[v] = V4{} + 1e30f;
        do {
            for (int v = 0; v < NV; v++) {
                V4 c, a, b;
                load(c, p + 4 * v); load(a, p + W + 4 * v); load(b, p + 2 * W + 4 * v);
                V4 f = c - a * x - b * y;
                zero[v] = f < zero[v] ? f : zero[v];
                load(c, p + 3 * W + 4 * v); load(a, p + 4 * W + 4 * v); load(b, p + 5 * W + 4 * v);
                f = c - a * x - b * y;
                one[v] = f < one[v] ? f : one[v];
            }
            p += 6 * W;
        } while (p != end);
        float out[W];
        const float gain = w ? invNv * w[s] : invNv;
        for (int v = 0; v < NV; v++) finishLanes(one[v] - zero[v], gain, out + 4 * v);
        const int* to = perm + (size_t)s * ETA;
        for (int k = 2; k < ETA; k++) llr[to[k]] = out[k - 2];
        llr[to[0]] = im < 0 ? -out[ETA - 2] : out[ETA - 2];
        llr[to[1]] = re < 0 ? -out[ETA - 1] : out[ETA - 1];
    }
}

DECT2_SIMD_BODY const float* regionLines(const DemapTable::Axis& ax, float z) {
    const int steps = (int)ax.first.size(), n = (int)ax.bp.size();
    const float t = (z - ax.lo) * ax.scale;
    int r = ax.first[(size_t)(t > 0 ? (t < (float)(steps - 1) ? (int)t : steps - 1) : 0)];
    while (r < n && z >= ax.bp[(size_t)r]) r++;
    return ax.line.data() + (size_t)r * 16;
}

template <int ETA>
DECT2_SIMD_BODY void axesBody(const DemapTable& t, const cf32* cells, int nc, float invNv, const float* w, const int* perm, float* llr) {
    constexpr int H = ETA / 2;
    for (int s = 0; s < nc; s++) {
        const float gain = w ? invNv * w[s] : invNv;
        const int* to = perm + (size_t)s * ETA;
        for (int d = 0; d < 2; d++) {
            const float z = d == 0 ? cells[s].real() : cells[s].imag();
            const float* line = regionLines(t.axis[d], z);
            float out[8];
            for (int v = 0; v < 2; v++) {
                V4 m, c;
                load(m, line + 4 * v); load(c, line + 8 + 4 * v);
                finishLanes(m * z + c, gain, out + 4 * v);
            }
            for (int i = 0; i < H; i++) llr[to[2 * i + (d == 0 ? 1 : 0)]] = out[i];   // real part: y1, y3, ...; imaginary part: y0, y2, ...
        }
    }
}

DECT2_SIMD_BODY void demapDispatchBody(const DemapTable& t, const cf32* cells, int nc, float invNv, const float* w, const int* perm, float* llr) {
    switch (t.eta) {
    case 2: planesBody<2>(t, cells, nc, invNv, w, perm, llr); break;
    case 4: planesBody<4>(t, cells, nc, invNv, w, perm, llr); break;
    case 6: planesBody<6>(t, cells, nc, invNv, w, perm, llr); break;
    case 8: planesBody<8>(t, cells, nc, invNv, w, perm, llr); break;
    case 10: axesBody<10>(t, cells, nc, invNv, w, perm, llr); break;
    case 12: axesBody<12>(t, cells, nc, invNv, w, perm, llr); break;
    }
}
DECT2_AVX2_DISPATCH(void, demapDispatch, (const DemapTable& t, const cf32* cells, int nc, float invNv, const float* w, const int* perm, float* llr), (t, cells, nc, invNv, w, perm, llr))

} // namespace

std::shared_ptr<const DemapTable> demapTable(int eta, int rate15, const std::vector<cf32>& points) {
    static std::mutex lock;
    static std::map<int, std::shared_ptr<const DemapTable>> made;
    const std::lock_guard<std::mutex> guard(lock);
    std::shared_ptr<const DemapTable>& slot = made[eta * 16 + (eta == 2 ? 0 : rate15)];
    if (slot) return slot;
    auto t = std::make_shared<DemapTable>();
    t->eta = eta;
    if (eta <= 8) buildPlanes(*t, points);
    else {
        // levels of each dimension by half-label (real part: bits y1, y3, ...; imaginary part: y0, y2, ...)
        const int half = eta / 2, L = 1 << half;
        for (int d = 0; d < 2; d++) {
            std::vector<float> level((size_t)L);
            for (int hl = 0; hl < L; hl++) {
                int label = 0;
                for (int i = 0; i < half; i++) label |= ((hl >> (half - 1 - i)) & 1) << (eta - 1 - (2 * i + (d == 0 ? 1 : 0)));
                level[(size_t)hl] = d == 0 ? points[(size_t)label].real() : points[(size_t)label].imag();
            }
            buildAxis(t->axis[d], level);
        }
    }
    slot = std::move(t);
    return slot;
}

void demapCells(const DemapTable& t, const cf32* cells, int nc, float invNv, const float* w, const int* perm, float* llr) { demapDispatch(t, cells, nc, invNv, w, perm, llr); }

} // namespace atsc3
} // namespace dect2
