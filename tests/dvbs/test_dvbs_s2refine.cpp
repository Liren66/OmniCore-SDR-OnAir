// DVB-S2 phase refinement: the fast version gives the symbols of the plain one (written out here with exact decisions and library functions) for all
// constellations and block lengths, and costs little.
#include "dect2/dvbs/dvbs_s2.h"
#include "../../core/src/dvbs/dvbs_s2refine.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <random>

using namespace dect2;
using namespace dect2::dvbs;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// The mean of the two nearest points (QPSK: of all four), weighted by how likely each is
static std::complex<double> expected(const cf32* c, int P, cf32 x, double s2) {
    if (P == 4) {
        const double a = std::sqrt(0.5);
        return {a * std::tanh(a * x.real() / s2), a * std::tanh(a * x.imag() / s2)};
    }
    double d1 = 1e9, d2 = 1e9; int i1 = 0, i2 = 0;
    for (int i = 0; i < P; i++) {
        const double d = std::norm(std::complex<double>(x) - std::complex<double>(c[i]));
        if (d < d1) { d2 = d1; i2 = i1; d1 = d; i1 = i; } else if (d < d2) { d2 = d; i2 = i; }
    }
    const double e = std::exp(-(d2 - d1) / (2 * s2));
    return (std::complex<double>(c[i1]) + e * std::complex<double>(c[i2])) / (1 + e);
}

static void plainRefine(std::vector<cf32>& x, int mod, int rate, double s2, int W) {
    const cf32* c = s2Constellation(mod, rate);
    const int P = s2ConstellationSize(mod), n = (int)x.size(), nb = n / W;
    for (int it = 0; it < 2; it++) {
        std::vector<std::complex<double>> acc((size_t)nb);
        for (int k = 0; k < n; k++) acc[(size_t)std::min(k / W, nb - 1)] += std::complex<double>(x[(size_t)k]) * std::conj(expected(c, P, x[(size_t)k], s2));
        std::vector<double> ph((size_t)nb);
        double most = 0;
        for (int b = 0; b < nb; b++) {
            std::complex<double> s = 2.0 * acc[(size_t)b];
            if (b > 0) s += acc[(size_t)b - 1];
            if (b + 1 < nb) s += acc[(size_t)b + 1];
            ph[(size_t)b] = std::arg(s);
            if (b > 0) ph[(size_t)b] = ph[(size_t)b - 1] + std::remainder(ph[(size_t)b] - ph[(size_t)b - 1], 2 * std::acos(-1.0));
            most = std::max(most, std::fabs(ph[(size_t)b]));
        }
        for (int k = 0; k < n; k++) {
            const double t = std::max(0.0, std::min(nb - 1.0, (k - 0.5 * W) / W));
            const int b = std::min((int)t, nb - 2);
            x[(size_t)k] = cf32(std::complex<double>(x[(size_t)k]) * std::polar(1.0, -(ph[(size_t)b] + (t - b) * (ph[(size_t)b + 1] - ph[(size_t)b]))));
        }
        if (most < 0.02) break;
    }
}

// a frame with noise and a wandering phase
static std::vector<cf32> frame(int mod, int rate, double s2, uint32_t seed) {
    std::mt19937 g(seed); std::normal_distribution<double> nd;
    const cf32* c = s2Constellation(mod, rate);
    std::vector<cf32> x((size_t)(64800 / (mod + 2)));
    double ph = 0.05;
    for (cf32& v : x) {
        ph += 0.002 * nd(g) - 0.0005 * ph;
        const double re = nd(g), im = nd(g);
        v = cf32(std::complex<double>(c[g() % (unsigned)s2ConstellationSize(mod)]) * std::polar(1.0, ph) + std::sqrt(s2) * std::complex<double>(re, im));
    }
    return x;
}

static double cpu() { return (double)std::clock() / CLOCKS_PER_SEC; }

int main() {
    struct Mode { const char* name; int mod, rate; double esdb; int W; };
    const Mode modes[] = {{"QPSK 1/2", kQpsk, 4, 1.0, 65}, {"QPSK 9/10", kQpsk, 10, 6.4, 19}, {"8PSK 3/5", k8psk, 4, 5.5, 23}, {"8PSK 2/3", k8psk, 5, 6.6, 18},
                          {"8PSK 2/3 strong", k8psk, 5, 12.0, 8}, {"16APSK 2/3", k16apsk, 5, 9.0, 10}, {"32APSK 3/4", k32apsk, 6, 12.7, 8}, {"32APSK 3/4, long blocks", k32apsk, 6, 14.0, 401}};
    uint32_t seed = 1;
    for (const Mode& m : modes) {
        const double s2 = 0.5 * std::pow(10.0, -m.esdb / 10);
        std::vector<cf32> a = frame(m.mod, m.rate, s2, seed++), b = a;
        const std::vector<cf32> in = a;
        plainRefine(a, m.mod, m.rate, s2, m.W);
        s2RefinePhase(b.data(), (int)b.size(), m.mod, m.rate, (float)s2, m.W);
        double d = 0, moved = 0;
        for (size_t k = 0; k < a.size(); k++) { d += std::norm(a[k] - b[k]); moved += std::norm(a[k] - in[k]); }
        d = std::sqrt(d / (double)a.size()); moved = std::sqrt(moved / (double)a.size());
        printf("%-24s correction %.4f, difference from the plain version %.6f\n", m.name, moved, d);
        CHECK(moved > 0.005, "%s: nothing was corrected", m.name);
        // the grid that finds the two nearest APSK points is coarse at the borders between cells: a little more room there
        CHECK(d < (m.mod >= k16apsk ? 5e-3 : 1e-3), "%s: %.6f away from the plain version", m.name, d);
    }

    // The cost of a symbol, in products of a chain where each waits for the one before (a unit that follows the clock of the processor)
#ifndef __APPLE__
    const double room = 3;
#else
    const double room = 1;
#endif
    double unit = 1e9, cost[2] = {1e9, 1e9};
    const Mode* timed[2] = {&modes[4], &modes[1]};
    volatile float sink = 0;
    for (int rep = 0; rep < 3; rep++) {
        float f = 1.f; const volatile float g = 0.9999999f; const float gg = g;
        long cnt = 0; double t0 = cpu(), t = 0;
        while (t < 0.4) { for (int i = 0; i < 1000000; i++) f = f * gg + 1e-9f; cnt += 1000000; t = cpu() - t0; }
        sink = f;
        unit = std::min(unit, t / (double)cnt);
        for (int q = 0; q < 2; q++) {
            const Mode& m = *timed[q];
            const double s2 = 0.5 * std::pow(10.0, -m.esdb / 10);
            const std::vector<cf32> in = frame(m.mod, m.rate, s2, 9);
            std::vector<cf32> x;
            cnt = 0; t0 = cpu(); t = 0;
            while (t < 0.4) { x = in; s2RefinePhase(x.data(), (int)x.size(), m.mod, m.rate, (float)s2, m.W); cnt += (long)x.size(); t = cpu() - t0; }
            cost[q] = std::min(cost[q], t / (double)cnt);
        }
    }
    (void)sink;
    for (int q = 0; q < 2; q++) {
        printf("%-24s %.2f ns a symbol = %.1f chained products (limit %.0f)\n", timed[q]->name, cost[q] * 1e9, cost[q] / unit, 6 * room);
        CHECK(cost[q] / unit < 6 * room, "%s: the refinement is too dear", timed[q]->name);
    }
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
