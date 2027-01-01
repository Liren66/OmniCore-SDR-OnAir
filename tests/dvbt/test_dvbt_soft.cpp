// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The soft values of the DVB-T receiver straight from the cells (core/src/dvbt/dvbt_soft.h) against the plain way in floating point: demap(), the
// bit de-interleaver, the scaling. On noise, on extreme cells and weights, with both ranges of the Viterbi decoders; and what they cost.
#include "../../core/src/dvbt/dvbt_soft.h"
#include "dect2/common/stable_random.h"
#include "dect2/common/stage_prof.h"
#include "dect2/dvbt/dvbt_fec.h"
#include <chrono>
#include <thread>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::dvbt;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL: " __VA_ARGS__); printf("\n"); } } } while (0)

struct Block { std::vector<cf32> cells; std::vector<float> n0; };
// kind 0: a flat channel; 1: weights over 30 dB; 2: also cells and weights that no signal gives
static Block block(int mod, int kind, size_t n, unsigned seed) {
    std::mt19937 rng(seed); normal_distribution<float> nd(0, 1);
    Block b; b.cells.resize(n); b.n0.resize(n);
    const int top = mod == kQpsk ? 1 : mod == k16Qam ? 3 : 7; const float u = mod == kQpsk ? std::sqrt(0.5f) : mod == k16Qam ? std::sqrt(0.1f) : std::sqrt(1 / 42.f);
    for (size_t i = 0; i < n; i++) {
        const float v = 0.02f * (kind ? std::pow(10.f, (float)(rng() % 301) / 100.f - 2.f) : 1.f), s = std::sqrt(v);
        auto level = [&] { return u * (float)(2 * (int)(rng() % (unsigned)(top + 1)) - top); };
        const float a = level(), c = level();
        b.cells[i] = {a + s * nd(rng), c + s * nd(rng)}; b.n0[i] = v;
        if (kind == 2 && rng() % 16 == 0) { b.cells[i] *= std::pow(10.f, (float)(rng() % 12)); b.n0[i] *= rng() % 2 ? 1e12f : 1e-12f; }
    }
    return b;
}
static double plainMean(const std::vector<float>& llr) { double m = 0; for (float x : llr) m += std::fabs(x); return m / (double)llr.size(); }

int main() {
    const char* name[] = {"QPSK", "16-QAM", "64-QAM"};
    for (int mod : {(int)kQpsk, (int)k16Qam, (int)k64Qam}) for (int kind = 0; kind < 3; kind++) for (int limit : {31, 127}) for (size_t n : {1512, 3024, 6048 * 4}) {
        const Block b = block(mod, kind, n, (unsigned)(mod * 100 + kind * 10 + limit));
        const size_t v = (size_t)bitsPerCell(mod);
        std::vector<float> llr(n * v), want(n * v);
        demap(b.cells.data(), b.n0.data(), (int)n, mod, 0, llr.data());
        bitDeinterleave(llr.data(), mod, (int)n, want.data());
        std::vector<uint64_t> packed(n);
        soft::packCells(mod, b.cells.data(), b.n0.data(), (int)n, packed.data());
        const double mean = plainMean(want), got = soft::meanLlr(mod, packed.data(), n);
        if (kind < 2) CHECK(std::fabs(got / mean - 1) < 0.002, "%s kind %d, %zu cells: mean %g, not %g", name[mod], kind, n, got, mean);
        const float scale = (float)((limit == 31 ? 14 : 22) / (kind < 2 ? mean : 25.0));
        std::vector<int8_t> q(n * v + soft::kSlack + 8, 99);
        soft::softBits(mod, packed.data(), n, scale, limit, q.data());
        size_t wrong = 0, off = 0; int worst = 0; float most = 0;
        for (size_t i = 0; i < n * v; i++) {
            const float w = std::max(-(float)limit, std::min((float)limit, want[i] * scale));
            const float d = std::fabs((float)q[i] - w);
            if (kind < 2) most = std::max(most, d);
            if (std::abs((int)q[i]) > limit || (std::fabs(w) > 2 && (q[i] > 0) != (w > 0))) wrong++;
            if (d > 0.51f) off++;
            worst = std::max(worst, std::abs((int)q[i]));
        }
        // weak cells are where whole units of the weights are too coarse (0.59 away then, and packets lost at the threshold)
        CHECK(most < 0.56f, "%s kind %d limit %d, %zu cells: a value is %.2f away", name[mod], kind, limit, n, most);
        CHECK(wrong == 0, "%s kind %d limit %d, %zu cells: %zu of %zu values are wrong", name[mod], kind, limit, n, wrong, n * v);
        if (kind == 0) CHECK(off < n * v / 20, "%s limit %d: %zu of %zu values are not the nearest", name[mod], limit, off, n * v);
        CHECK(q[n * v + soft::kSlack] == 99, "%s: written behind the slack", name[mod]);
    }
    // the interleaver of the cells is the one of the plain way
    for (int mode : {(int)k2K, (int)k4K, (int)k8K}) for (bool deep : {false, true}) for (bool odd : {false, true}) {
        Params p; p.mode = mode; p.indepth = deep;
        const int n = dataCarriers(mode) * interleaverSymbols(p);
        std::vector<cf32> c((size_t)n), d((size_t)n); std::vector<float> a((size_t)n), e((size_t)n); std::vector<uint64_t> u((size_t)n), w((size_t)n);
        for (int i = 0; i < n; i++) { c[i] = {(float)i, 0}; u[i] = (uint64_t)i; }
        blockDeinterleave(p, odd, c.data(), a.data(), d.data(), e.data());
        cellDeinterleave(p, odd, u.data(), w.data());
        int bad = 0;
        for (int i = 0; i < n; i++) bad += w[i] != (uint64_t)d[i].real();
        CHECK(!bad, "mode %d deep %d odd %d: %d cells in the wrong place", mode, deep, odd, bad);
    }

    // What the error correction spends on the soft values (its own stages) against the plain way over the same cells, 8K 64-QAM: 1.1 when it went the
    // plain way itself, 0.35 with the integers on Apple silicon. On x86 it depends on the processor: the plain way is quick on an AMD EPYC 9V45, and the
    // integers take 0.64 to 0.74 of it there, the same in every round and with nothing beside them (runs 53139997778, 53140451613, 53140804649).
    // The smallest of several runs, the two in turn; they last 0.3 s, so one busy moment of the machine can cover them all: then it measures for
    // some seconds more, which does not help a slow way.
#if DVBT_SOFT_NEON
    const double limit = 0.6;
#else
    const double limit = 0.85;
#endif
    Params p; p.mode = k8K; p.mod = k64Qam;
    const Block b = block(k64Qam, 1, 6048, 5);
    double plain = 1e9, own = 1e9;
    std::vector<cf32> c(6048); std::vector<float> n(6048), llr(6048 * 6), all(6048 * 6 * 16); std::vector<int8_t> q(all.size());
    FecDecoder fec; fec.configure(p);
    prof::stageProfEnable(true);
    for (int run = 0; run < 15 || (run < 300 && own >= limit * plain); run++) {
        if (run >= 15) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        prof::stageProfReset();
        {
            DECT2_STAGE("test.plain");
            for (int s = 0; s < 16; s++) {
                blockDeinterleave(p, s & 1, b.cells.data(), b.n0.data(), c.data(), n.data());
                demap(c.data(), n.data(), 6048, k64Qam, 0, llr.data());
                bitDeinterleave(llr.data(), k64Qam, 6048, all.data() + s * 6048 * 6);
            }
            Viterbi::quantise(all.data(), all.size(), 0.1f, q.data());
        }
        fec.reset();
        for (int s = 0; s < 16; s++) fec.pushSymbol(b.cells.data(), b.n0.data(), s);
        std::map<std::string, double> t;
        for (const auto& e : prof::stageProfSnapshot()) t[e.first] = e.second.first;
        plain = std::min(plain, t["test.plain"]); own = std::min(own, t["dvbt.demap"] + t["dvbt.quantise"]);
    }
    prof::stageProfEnable(false);
    printf("  the soft values cost %.2f of the plain way (%.3f ms against %.3f ms)\n", own / plain, own * 1e3, plain * 1e3);
#if DVBT_SOFT_NEON || DVBT_SOFT_SSE2
    CHECK(own > 0 && own < limit * plain, "the soft values cost %.2f of the plain way", own / plain);
#endif

    printf(fails ? "%d failure(s)\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
