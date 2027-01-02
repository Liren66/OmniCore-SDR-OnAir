// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-S2 and S2X soft demapper: s2DemapCodeword gives the values of the plain demapper and bit deinterleaver written out here, for every modulation
// and code rate, normal and short frames, and nothing for the bits of a symbol the receiver took out.
#include "../common/test_util.h"
#include "dect2/dvbs/dvbs_s2.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::dvbs;

// log(1 + exp(-x)) in straight pieces, as the receiver has it for 16APSK
static double pieces(double x) { return std::max({0.0, 0.693147 - 0.41 * x, 0.465 - 0.175 * x, 0.195 - 0.048 * x}); }

// One symbol after the other, one bit after the other, each value to the place its bit has in the code word
static std::vector<double> plain(const std::vector<cf32>& sym, int nldpc, int mod, int rate, double sigma2) {
    const int m = mod + 2, P = 1 << m, rows = (mod == k128apsk ? nldpc + 6 : nldpc) / m;
    const cf32* c = s2Constellation(mod, rate);
    int cols[8];
    s2InterleavePattern(mod, rate, cols);
    std::vector<double> out((size_t)nldpc, 1e9);
    for (int i = 0; i < rows; i++)
        for (int b = 0; b < m; b++) {
            double a[2] = {1e30, 1e30}, s[2] = {1e30, 1e30};    // the smallest and the second smallest squared distance, bit 0 and bit 1
            for (int p = 0; p < P; p++) {
                const int v = (p >> (m - 1 - b)) & 1;
                const double d = std::norm(std::complex<double>(sym[(size_t)i]) - std::complex<double>(c[p]));
                if (d < a[v]) { s[v] = a[v]; a[v] = d; } else if (d < s[v]) s[v] = d;
            }
            const double w = 1 / (2 * sigma2);
            double l = (a[1] - a[0]) * w;
            if (mod == k16apsk) l += pieces((s[0] - a[0]) * w) - pieces((s[1] - a[1]) * w);
            if (sym[(size_t)i] == cf32(0.f, 0.f)) l = 0;
            const int at = mod == kQpsk ? i * m + b : cols[b] * rows + i;
            if (at < nldpc) out[(size_t)at] = l;
        }
    return out;
}

int main() {
    std::mt19937 rg(7);
    std::normal_distribution<float> nd;
    int frames[kS2Mods][2] = {};
    double worst = 0;
    for (int mod = 0; mod < kS2Mods; mod++)
        for (int rate = 0; rate < kS2Rates + kS2xModcods; rate++)
            for (int sh = 0; sh < 2; sh++) {
                const S2Dims d = s2Dims(mod, rate, sh != 0);
                if (!d.ok) continue;
                frames[mod][sh]++;
                const float sigma2 = (float)(0.5 * std::pow(10.0, -0.1 * s2QefEsN0(mod, rate, sh != 0))), sd = std::sqrt(sigma2);
                std::vector<cf32> x((size_t)d.xfecSymbols);
                for (cf32& v : x) v = s2Constellation(mod, rate)[rg() % (unsigned)s2ConstellationSize(mod)] + cf32(nd(rg), nd(rg)) * sd;
                int taken = 0;
                for (size_t k = 5; k < x.size(); k += 1 + rg() % 97) { x[k] = cf32(0.f, taken & 1 ? -0.f : 0.f); taken++; }
                x.back() = cf32(0.f, 0.f);
                const std::vector<double> want = plain(x, d.nldpc, mod, rate, sigma2);
                std::vector<float> got((size_t)d.nldpc + 32, 77.f);
                s2DemapCodeword(x.data(), d.nldpc, mod, rate, sigma2, got.data());
                double sum = 0, most = 0; int zeros = 0, wantZeros = 0;
                for (int i = 0; i < d.nldpc; i++) {
                    const double e = std::fabs(got[(size_t)i] - want[(size_t)i]);
                    sum += e * e; most = std::max(most, e);
                    if (want[(size_t)i] == 0) { wantZeros++; zeros += got[(size_t)i] == 0.f; }
                }
                const double rms = std::sqrt(sum / d.nldpc);
                worst = std::max(worst, rms);
                CHECK(rms < 1e-4 && most < 2e-3, "%s %s %s: rms %g, largest difference %g", s2ModNameFor(mod, rate), s2RateName(rate), sh ? "short" : "normal", rms, most);
                CHECK(zeros == wantZeros && zeros >= (taken - 1) * d.bitsPerSym - 6, "%s %s: %d of %d unknown bits are 0", s2ModNameFor(mod, rate), s2RateName(rate), zeros, wantZeros);
                CHECK(std::all_of(got.begin() + d.nldpc, got.end(), [](float v) { return v == 77.f; }), "%s %s: written past the end", s2ModNameFor(mod, rate), s2RateName(rate));
                // the two steps that others use give the same
                std::vector<float> bySym((size_t)d.xfecSymbols * (size_t)d.bitsPerSym), two((size_t)d.nldpc);
                s2Demap(x.data(), d.xfecSymbols, mod, rate, sigma2, bySym.data());
                s2BitDeinterleaveLlr(bySym.data(), d.nldpc, mod, rate, two.data());
                int differ = 0;
                for (int i = 0; i < d.nldpc; i++) differ += two[(size_t)i] != got[(size_t)i];
                CHECK(differ == 0, "%s %s: %d values differ from those in two steps", s2ModNameFor(mod, rate), s2RateName(rate), differ);
            }
    for (int mod = 0; mod < kS2Mods; mod++) {
        printf("%-8s %d normal, %d short\n", s2ModName(mod), frames[mod][0], frames[mod][1]);
        CHECK(frames[mod][0] > 0, "%s: no frame tried", s2ModName(mod));
    }
    printf("largest rms difference %.2g\n", worst);
    return testSummary("dvbs_s2demap");
}
