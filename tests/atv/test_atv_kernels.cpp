// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV: the vector loops of the picture decoder against plain reference code, on random and on extreme input.
#include "../../core/src/atv/atv_chroma_avg.h"
#include "../../core/src/atv/atv_fm.h"
#include "../../core/src/atv/atv_fm_kernels.h"
#include "../../core/src/atv/atv_sound_kernels.h"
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

// ---- the loops of the FM demodulator against double precision
static void fmLoops() {
    double wD = 0, wF = 0, wH = 0;
    for (size_t n : {1, 2, 7, 8, 9, 15, 16, 17, 31, 32, 33, 511, 512, 513, 1023, 1024, 1025, 3000}) {
        std::vector<cf32> x(n);
        for (size_t k = 0; k < n; k++) { const float a = std::pow(10.f, uni(-12.f, 12.f)); x[k] = std::polar(k % 5 ? 1.f : a, uni(-3.f, 3.f)); }
        std::vector<float> d(n + 8);
        float pr = 0.3f, pi = -0.4f;
        fmvec::discriminate(x.data(), n, pr, pi, d.data());
        std::complex<double> p(0.3f, -0.4f);
        for (size_t k = 0; k < n; k++) { const std::complex<double> c(x[k].real(), x[k].imag()); wD = std::max(wD, std::fabs(std::remainder(d[k] - std::arg(c * std::conj(p)), 2 * 3.14159265358979))); p = c; }
        CHECK(pr == x[n - 1].real() && pi == x[n - 1].imag(), "the discriminator keeps the last sample");
        for (int D : {1, 2, 3, 6, 7, 16, 17}) for (int nT : {8, 64, 176, 256, 264}) {
            std::vector<float> in(n * (size_t)D + (size_t)nT), h((size_t)nT), o(n + 1, 77.f);
            for (float& v : in) v = uni(-1.f, 1.f);
            for (float& v : h) v = uni(-1.f, 1.f) / (float)nT;
            fmvec::decimFir(in.data(), h.data(), nT, D, o.data(), n);
            for (size_t m = 0; m < n; m++) { double s = 0; for (int t = 0; t < nT; t++) s += (double)in[m * (size_t)D + (size_t)t] * h[(size_t)t]; wF = std::max(wF, std::fabs(s - o[m])); }
            CHECK(o[n] == 77.f, "the low-pass writes no more than asked");
        }
        std::vector<float> c(n + 30), q(n + 1, 77.f), h(8);
        for (float& v : c) v = uni(-1.f, 1.f);
        for (float& v : h) v = uni(-1.f, 1.f);
        fmvec::hilbert(c.data() + 15, h.data(), q.data(), n);
        for (size_t m = 0; m < n; m++) { double s = 0; for (size_t j = 0; j < 8; j++) s += (double)h[j] * ((double)c[m + 14 - 2 * j] - c[m + 16 + 2 * j]); wH = std::max(wH, std::fabs(s - q[m])); }
        CHECK(q[n] == 77.f, "the Hilbert filter writes no more than asked");
    }
    std::printf("off by at most: discriminator %.1e rad, low-pass %.1e, Hilbert filter %.1e\n", wD, wF, wH);
    CHECK(wD < 1e-6 && wF < 1e-6 && wH < 3e-6, "the loops follow the formulas");
    // zero, infinite and not a number: silence, and only where they are
    std::vector<cf32> x(64, cf32(1, 0));
    x[10] = 0; x[20] = cf32(INFINITY, 1); x[30] = cf32(NAN, 0); x[40] = cf32(3e38f, 3e38f);
    std::vector<float> d(72);
    float pr = 0, pi = 0;
    fmvec::discriminate(x.data(), 64, pr, pi, d.data());
    bool ok = true;
    for (int k = 0; k < 64; k++) ok = ok && std::isfinite(d[(size_t)k]) && ((k >= 40 && k < 42) || d[(size_t)k] == 0.f);
    CHECK(ok, "samples without an angle give 0");
}

// ---- the demodulator gives the same video whatever the size of the blocks
static void fmBlocks() {
    for (double fs : {10e6, 20e6, 61.44e6, 200e6}) {
        std::vector<cf32> x(70000);
        float ph = 0;
        for (cf32& v : x) { ph = std::remainder(ph + uni(-0.6f, 0.9f), 6.2831853f); v = std::polar(1.f, ph); }
        std::vector<float> v0, q0;
        for (size_t blk : {x.size(), (size_t)777, (size_t)5}) {
            AtvFmDemod f;
            f.configure(fs);
            std::vector<float> v, q;
            for (size_t k = 0; k < x.size(); k += blk) { const size_t m = f.process(x.data() + k, std::min(blk, x.size() - k)); v.insert(v.end(), f.v(), f.v() + m); q.insert(q.end(), f.q(), f.q() + m); }
            if (v0.empty()) { v0 = v; q0 = q; }
            CHECK(v.size() == v0.size() && v.size() >= x.size() / (size_t)f.decimation() - 1, "the number of video samples");
            double w = 0;
            for (size_t k = 0; k < std::min(v.size(), v0.size()); k++) w = std::max({w, (double)std::fabs(v[k] - v0[k]), (double)std::fabs(q[k] - q0[k])});
            CHECK(w < 1e-5, "the same video in blocks of any size");
        }
    }
}

// ---- the loops of the second sound against double precision
static void soundLoops() {
    double wT = 0, wF = 0;
    std::complex<double> p = std::polar(1.0, 0.7), want = p;       // the phase goes on from call to call
    for (size_t n : {1, 7, 8, 9, 255, 256, 257, 777, 70000}) {
        const std::complex<double> r = std::polar(1.0, (double)uni(-3.f, 3.f));
        std::vector<cf32> x(n);
        for (cf32& v : x) v = cf32(uni(-1.f, 1.f), uni(-1.f, 1.f));
        std::vector<float> a(n + 1, 77.f), b(n + 1, 77.f);
        sndvec::turn(x.data(), n, p, r, a.data(), b.data());
        for (size_t k = 0; k < n; k++) {
            const std::complex<double> w = std::complex<double>(x[k].real(), x[k].imag()) * want * std::polar(1.0, std::remainder(std::arg(r) * (double)k, 2 * 3.14159265358979323846));
            wT = std::max({wT, std::fabs(w.real() - a[k]), std::fabs(w.imag() - b[k])});
        }
        want *= std::polar(1.0, std::remainder(std::arg(r) * (double)n, 2 * 3.14159265358979323846));
        CHECK(std::abs(p - want) < 1e-9 && a[n] == 77.f && b[n] == 77.f, "the mixer keeps its phase and writes no more than asked");
        want = p;
        for (size_t D : {1, 3, 8, 26}) for (size_t nT : {1, 8, 31, 32, 45, 48, 417}) {
            const size_t m = std::min<size_t>(n, 300);
            std::vector<float> in(m * D + nT), h(nT), o(m + 1, 77.f);
            for (float& v : in) v = uni(-1.f, 1.f);
            for (float& v : h) v = uni(-1.f, 1.f) / (float)nT;
            sndvec::farFir(in.data(), D, h.data(), nT, o.data(), m);
            for (size_t k = 0; k < m; k++) { double s = 0; for (size_t t = 0; t < nT; t++) s += (double)in[k * D + t] * h[t]; wF = std::max(wF, std::fabs(s - o[k])); }
            CHECK(o[m] == 77.f, "the long filter writes no more than asked");
        }
    }
    std::printf("off by at most: mixer %.1e, long filter %.1e\n", wT, wF);
    CHECK(wT < 5e-6 && wF < 1e-6, "the loops of the second sound follow the formulas");
}

int main() {
    median();
    average();
    fmLoops();
    fmBlocks();
    soundLoops();
    std::printf(fails ? "atv_kernels FAILED\n" : "atv_kernels ok\n");
    return fails ? 1 : 0;
}
