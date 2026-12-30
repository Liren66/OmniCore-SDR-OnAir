// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV: the vector loops of the picture decoder against plain reference code, on random and on extreme input.
#include "../../core/src/atv/atv_chroma_avg.h"
#include <cstdio>
#include <random>
using namespace dect2;
static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { std::printf("FAIL: %s\n", msg); fails++; } } while (0)

static std::mt19937 rng(7);
static float uni(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); }

// ---- the median: exactly what a full sort gives, whatever the guess
static void median() {
    bool same = true;
    for (int t = 0; t < 4000; t++) {
        const int n = 1 + (int)(rng() % 800), kind = (int)(rng() % 7);
        std::vector<float> v((size_t)n), tmp((size_t)n);
        for (float& a : v) a = kind == 0 ? uni(0.f, 1.f) : kind == 1 ? 0.f : kind == 2 ? 0.25f : kind == 3 ? (float)(rng() % 4) : kind == 4 ? std::pow(10.f, uni(-38.f, 37.f))
                             : kind == 5 ? 0.05f + uni(-0.01f, 0.01f) : (rng() & 1 ? 1e-40f : 3e38f);
        std::vector<float> s = v;
        std::sort(s.begin(), s.end());
        const int k = t & 1 ? n / 2 : (int)(rng() % (unsigned)n);
        const float inf = std::numeric_limits<float>::infinity();
        for (float g : {0.f, s[(size_t)k], s[(size_t)k] * 1.03f, 1e-30f, 1e29f, 0.05f, inf, -1.f, std::nanf("")}) same = same && atvchroma::nthNear(v.data(), n, k, g, tmp.data()) == s[(size_t)k];
    }
    CHECK(same, "the median is the one of a full sort");
    std::vector<float> v(100, 1.f), tmp(100);
    for (size_t k = 0; k < 40; k++) v[k * 2] = std::nanf("");
    CHECK(atvchroma::nthNear(v.data(), 100, 50, 1.f, tmp.data()) == 1.f, "values that are not numbers count as the largest");
    std::fill(v.begin(), v.end(), std::nanf(""));
    CHECK(std::isinf(atvchroma::nthNear(v.data(), 100, 50, 1.f, tmp.data())), "a row without numbers has no median");
}

// ---- the whole average against the formula written out pixel by pixel
struct Plain {
    int W, H;
    std::vector<double> u, v, y;
    std::vector<bool> seen;
    Plain(int w, int h) : W(w), H(h), u((size_t)(w * (h + 2))), v(u), y(u), seen((size_t)h + 2) {}
    void apply(int row, const float* yraw, double cY, double ky, double ko, std::vector<double>& cu, std::vector<double>& cv) {
        const size_t o = (size_t)(row * W), w = (size_t)W;
        std::vector<double> d(w), sm(w);
        for (int x = 0; x < W; x++) { const double n = (cY - yraw[x]) * ky - ko; d[(size_t)x] = std::fabs(n - y[o + (size_t)x]); y[o + (size_t)x] = n; }
        if (!seen[(size_t)row]) { seen[(size_t)row] = true; std::copy(cu.begin(), cu.end(), u.begin() + (std::ptrdiff_t)o); std::copy(cv.begin(), cv.end(), v.begin() + (std::ptrdiff_t)o); return; }
        for (int x = 0; x < W; x++) {
            int c = 0;
            for (int k = std::max(0, x - 4); k <= std::min(W - 1, x + 4); k++, c++) sm[(size_t)x] += d[(size_t)k];
            sm[(size_t)x] /= c;
        }
        std::vector<double> s = sm;
        std::sort(s.begin(), s.end());
        const double thr = 0.035 + 1.5 * s[w / 2];
        const bool nb = row > 0 && seen[(size_t)row - 1] && seen[(size_t)row + 1];
        for (size_t x = 0; x < w; x++) {
            const double st = std::min(1.0, std::max(0.0, 2 - sm[x] / thr)), k = 1 - 0.62 * st, g = nb ? 0.25 * st : 0.0;
            u[o + x] += k * (cu[x] - u[o + x]); v[o + x] += k * (cv[x] - v[o + x]);
            cu[x] = (1 - 2 * g) * u[o + x] + (nb ? g * (u[o + x - w] + u[o + x + w]) : 0.0);
            cv[x] = (1 - 2 * g) * v[o + x] + (nb ? g * (v[o + x - w] + v[o + x + w]) : 0.0);
        }
    }
};

static void average() {
    for (int W : {1, 3, 7, 8, 9, 10, 17, 64, 719, 720, 1023}) {
        const int H = 12;
        AtvChromaAvg a;
        Plain p(W, H);
        double worst = 0;
        uint64_t stamp = 1;
        std::vector<float> base((size_t)(W * H));
        for (float& b : base) b = uni(0.f, 1.f);
        for (int f = 0; f < 12; f++) for (int r = 0; r < H; r++) {
            const float noise = f % 4 == 3 ? 0.f : 0.03f * (float)(r + 1);
            std::vector<float> y((size_t)W), cu((size_t)W), cv((size_t)W);
            for (int x = 0; x < W; x++) {
                const bool moved = f > 5 && x > W / 3 && x < W / 2;             // a part that moves
                y[(size_t)x] = (moved ? uni(0.f, 1.f) : base[(size_t)(r * W + x)]) + noise * uni(-1.f, 1.f);
                cu[(size_t)x] = uni(-0.6f, 0.6f); cv[(size_t)x] = uni(-0.6f, 0.6f);
            }
            std::vector<double> du(cu.begin(), cu.end()), dv(cv.begin(), cv.end());
            a.apply(stamp++, r, W, y.data(), 0.7f, 1.3f, 0.05f, cu.data(), cv.data());
            p.apply(r, y.data(), 0.7f, 1.3f, 0.05f, du, dv);
            for (size_t x = 0; x < (size_t)W; x++) worst = std::max({worst, std::fabs(cu[x] - du[x]), std::fabs(cv[x] - dv[x])});
        }
        if (!(worst < 1e-5)) std::printf("width %d: off by %g\n", W, worst);
        CHECK(worst < 1e-5, "the average follows the formula");
    }
}

int main() {
    median();
    average();
    std::printf(fails ? "atv_kernels FAILED\n" : "atv_kernels ok\n");
    return fails ? 1 : 0;
}
