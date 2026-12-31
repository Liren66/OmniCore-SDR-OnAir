// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decoder that walks along error-free stretches (dvbt/clean_viterbi.h) against the exact Viterbi decoder: the same soft values, every code
// rate, from no noise to far below the threshold, handed over in pieces of different lengths.
#include "dect2/common/stable_random.h"
#include "dect2/dvbt/clean_viterbi.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
using namespace dect2::dvbt;

int main() {
    int fails = 0;
    constexpr size_t L = 192, kBits = 400000;
    const double level[5][4] = {{0, 0.7, 0.9, 1.1}, {0, 0.55, 0.68, 0.85}, {0, 0.45, 0.6, 0.75}, {0, 0.4, 0.52, 0.65}, {0, 0.35, 0.48, 0.6}};
    for (int rate = 0; rate < 5; rate++) for (int nl = 0; nl < 4; nl++) {
        std::mt19937 rng((unsigned)(rate * 10 + nl));
        dect2::normal_distribution<float> nd(0.f, 1.f);
        std::vector<uint8_t> bits(kBits), coded;
        for (uint8_t& b : bits) b = (uint8_t)(rng() >> 31);
        InnerEncoder enc(rate);
        enc.encode(bits, coded);
        std::vector<float> llr(coded.size());
        for (size_t i = 0; i < llr.size(); i++) llr[i] = (coded[i] ? -1.f : 1.f) + (float)level[rate][nl] * nd(rng);
        std::vector<int8_t> soft;
        Viterbi::depuncture(llr.data(), llr.size(), rate, 0, soft, 22.f);
        const size_t steps = std::min(kBits, soft.size() / 2);
        soft.resize(2 * steps);
        std::vector<uint8_t> exact, all, part;
        long mExact = 0, mAll = 0, m = 0;
        Viterbi::decode(soft, exact, 1, &mExact);
        // in pieces, as the receivers do: each with the L steps before and behind
        CleanViterbi c;
        for (size_t a = 0; a < steps;) {
            const size_t b = std::min(steps, a + 1 + rng() % 60000), lo = a > L ? a - L : 0, hi = std::min(steps, b + L);
            const std::vector<int8_t> w(soft.begin() + (ptrdiff_t)(2 * lo), soft.begin() + (ptrdiff_t)(2 * hi));
            c.decode(w, a - lo, b - lo, rate, part, &m);
            all.insert(all.end(), part.begin(), part.end());
            mAll += m;
            a = b;
        }
        long eExact = 0, eAll = 0, differ = 0;
        for (size_t i = 0; i + 32 < steps; i++) { eExact += exact[i] != bits[i]; eAll += all[i] != bits[i]; differ += exact[i] != all[i]; }
        printf("rate %d noise %.2f: bit errors %ld exact, %ld here, %ld bits differ\n", rate, level[rate][nl], eExact, eAll, differ);
        if (all.size() != steps) { printf("FAIL: %zu bits of %zu\n", all.size(), steps); fails++; }
        if (nl == 0 && eAll) { printf("FAIL: errors without noise\n"); fails++; }
        if ((double)eAll > (double)eExact * 1.02 + 20) { printf("FAIL: more bit errors than the exact decoder\n"); fails++; }
        // (the exact decoder counts the overlaps of its chunks twice, about 2.3 % of the steps)
        if (std::fabs((double)(mAll - mExact)) > 0.03 * (double)std::labs(mExact)) { printf("FAIL: metric %ld, exact %ld\n", mAll, mExact); fails++; }
    }
    return fails ? 1 : 0;
}
