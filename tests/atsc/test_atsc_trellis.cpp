// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The 8-VSB trellis decoder: the path it finds is the one a plain search over all eight states finds (written here from the tables of A/53), from a
// strong signal to one under the threshold, and what a symbol costs, against a chain of dependent products timed in the same program.
#include "../common/cpu_time.h"
#include "dect2/atsc/atsc.h"
#include "dect2/common/stable_random.h"
#include "dect2/common/stage_prof.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::atsc;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static double chainNs() {
    const int n = 20000000;
    double best = 1e9;
    for (int r = 0; r < 5; r++) {
        volatile float seed = 1.0000001f;
        const float m = seed;
        float v = 1.f;
        const double t0 = processCpuSecs();
        // Windows counts this time in ticks of 15.6 ms, and a fast processor does the loop in less: one product then took "0 ns". There it goes on for half a second
        double took = 0, done = 0;
        do {
            for (int i = 0; i < n; i++) v *= m;
            done += n;
            took = processCpuSecs() - t0;
        } while (cpuClockCoarse() && took < 0.5);
        seed = v;
        best = std::min(best, took / done * 1e9);
    }
    return best;
}

// One encoder's symbols by the full search. next/out[state * 4 + dibit], as in the encoder.
static std::vector<int> fullSearch(const std::vector<float>& x) {
    static const int next[32] = {0, 1, 4, 5, 2, 3, 6, 7, 1, 0, 5, 4, 3, 2, 7, 6, 4, 5, 0, 1, 6, 7, 2, 3, 5, 4, 1, 0, 7, 6, 3, 2};
    static const int out[32] = {0, 2, 4, 6, 1, 3, 5, 7, 0, 2, 4, 6, 1, 3, 5, 7, 4, 6, 0, 2, 5, 7, 1, 3, 4, 6, 0, 2, 5, 7, 1, 3};
    double pm[8] = {};
    std::vector<int> from(x.size() * 8), sym(x.size());
    for (size_t t = 0; t < x.size(); t++) {
        double nm[8];
        std::fill(nm, nm + 8, 1e30);
        for (int i = 0; i < 32; i++) {
            const double e = x[t] - (2 * out[i] - 7), m = pm[i / 4] + e * e;
            if (m < nm[next[i]]) { nm[next[i]] = m; from[t * 8 + next[i]] = i; }
        }
        std::copy(nm, nm + 8, pm);
    }
    int s = (int)(std::min_element(pm, pm + 8) - pm);
    for (size_t t = x.size(); t-- > 0;) { const int i = from[t * 8 + s]; sym[t] = out[i]; s = i / 4; }
    return sym;
}

int main() {
    // the twelve encoders take the data symbols in turn; the first segment of twelve starts with encoder 0 and each segment moves on by the sync's four
    std::mt19937 rng(7);
    FieldEncoder enc;
    std::vector<uint8_t> ts(312 * 188), sent((size_t)kFieldSyms), got((size_t)kFieldSyms), out(312 * 188);
    std::vector<float> lv((size_t)kFieldSyms);
    const int kFields = 12;
    for (double snr : {40.0, 16.0, 14.0, 10.0}) {
        dect2::normal_distribution<float> nd(0.f, (float)std::sqrt(21.0 / std::pow(10.0, snr / 10.0)));
        FieldDecoder dec;
        for (auto& b : ts) b = (uint8_t)rng();
        for (int p = 0; p < 312; p++) ts[(size_t)p * 188] = 0x47;
        enc.encode(ts.data(), 0, sent.data());
        for (size_t i = 0; i < lv.size(); i++) lv[i] = levelOf(sent[i]) + nd(rng);
        dec.decode(lv.data(), out.data(), nullptr, got.data());
        long differ = 0, wrong = 0;
        const TrellisMap& tm = trellisMap();
        for (int e = 0; e < kNumEnc; e++) {
            std::vector<float> x;
            std::vector<size_t> at;
            for (int blk = 0; blk < 26; blk++) for (int k = 0; k < 828; k++) { at.push_back((size_t)(1 + blk * 12) * kSegSyms + tm.symPos[e][k]); x.push_back(lv[at.back()]); }
            const std::vector<int> want = fullSearch(x);
            for (size_t i = 0; i < want.size(); i++) { differ += want[i] != got[at[i]]; wrong += want[i] != sent[at[i]]; }
        }
        printf("  %.0f dB: %ld symbols off the path of the full search, which has %ld of %d wrong\n", snr, differ, wrong, 312 * 828);
        CHECK(differ <= 8, "%.0f dB: %ld symbols differ from the full search", snr, differ);   // equal distances may go either way in the last digit
    }

    const double chain = chainNs();
    dect2::normal_distribution<float> nd(0.f, 0.8f);
    for (size_t i = 0; i < lv.size(); i++) lv[i] = levelOf(sent[i]) + nd(rng);
    double best = 1e9;
    for (int r = 0; r < 5; r++) {
        FieldDecoder dec;
        dect2::prof::stageProfReset();
        dect2::prof::stageProfEnable(true);
        for (int f = 0; f < kFields; f++) dec.decode(lv.data(), out.data(), nullptr, got.data());
        dect2::prof::stageProfEnable(false);
        for (const auto& s : dect2::prof::stageProfSnapshot())
            if (s.first == "atsc.trellis") best = std::min(best, s.second.first * 1e9 / ((double)kFields * 312 * 828));
    }
    printf("  one product %.2f ns; a symbol costs %.2f products\n", chain, best / chain);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;   // other compilers and processors, shared machines
#endif
#ifdef __OPTIMIZE__
    CHECK(best / chain < 3.8 * room, "a symbol costs %.2f products", best / chain);
#endif
    if (!fails) printf("atsc_trellis: OK\n");
    return fails ? 1 : 0;
}
