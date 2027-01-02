// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decoder that walks along error-free stretches (dvbt/clean_viterbi.h) against the exact Viterbi decoder: the same soft values, every code
// rate, from no noise to far below the threshold, handed over in pieces of different lengths.
#include "dect2/common/stable_random.h"
#include "dect2/dvbt/clean_viterbi.h"
#include "dect2/fec/fec_proto.h"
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
        // in pieces, as the receivers do: each with at least the L steps before and behind, from the start of a puncturing period on
        std::vector<int8_t> sent(llr.size());
        Viterbi::quantise(llr.data(), llr.size(), 22.f, sent.data());
        const size_t P = (size_t)CleanViterbi::period(rate);
        CleanViterbi c;
        for (size_t a = 0; a < steps;) {
            const size_t b = std::min(steps, a + 1 + rng() % 60000), lo = a > L ? (a - L) / P : 0, hi = std::min(steps / P, (b + L + P - 1) / P);
            c.decode(sent.data() + lo * (P + 1), (hi - lo) * (P + 1), rate, a - lo * P, std::min(b, hi * P) - lo * P, part, &m);
            for (size_t i = 0; i < std::min(b, hi * P) - a; i++) all.push_back(part[i / 8] >> (7 - i % 8) & 1);
            mAll += m;
            a = b;
        }
        while (all.size() < steps) all.push_back(exact[all.size()]);   // (the bits do not end with a period: the last steps have no whole one)
        long eExact = 0, eAll = 0, differ = 0;
        for (size_t i = 0; i + 32 < steps; i++) { eExact += exact[i] != bits[i]; eAll += all[i] != bits[i]; differ += exact[i] != all[i]; }
        printf("rate %d noise %.2f: bit errors %ld exact, %ld here, %ld bits differ\n", rate, level[rate][nl], eExact, eAll, differ);
        if (all.size() != steps) { printf("FAIL: %zu bits of %zu\n", all.size(), steps); fails++; }
        if (nl == 0 && eAll) { printf("FAIL: errors without noise\n"); fails++; }
        if ((double)eAll > (double)eExact * 1.02 + 20) { printf("FAIL: more bit errors than the exact decoder\n"); fails++; }
        // (the exact decoder counts the overlaps of its chunks twice, about 2.3 % of the steps)
        if (std::fabs((double)(mAll - mExact)) > 0.03 * (double)std::labs(mExact)) { printf("FAIL: metric %ld, exact %ld\n", mAll, mExact); fails++; }
    }
    // A signal that changes between good and bad, in blocks as the receivers hand them over: the decoder goes from walking to decoding whole blocks
    // and back, in one thread and sharing the long stretches out. Its bits are the full decoder's and so is what it says of the agreement.
    for (int rate = 0; rate < 5; rate++) for (int shared = 0; shared < 2; shared++) {
        const bool fast8 = shared && dect2::fecp::viterbi8x2Available();
        const size_t P = (size_t)CleanViterbi::period(rate), B = 840 * 90, blocks = 12, steps = B * blocks;
        std::mt19937 rng((unsigned)(500 + rate));
        dect2::normal_distribution<float> nd(0.f, 1.f);
        std::vector<uint8_t> bits(steps), coded;
        for (uint8_t& b : bits) b = (uint8_t)(rng() >> 31);
        InnerEncoder enc(rate);
        enc.encode(bits, coded);
        std::vector<float> llr(coded.size());
        // two blocks of each kind; the changes lie a third into a block
        for (size_t i = 0; i < llr.size(); i++) {
            const size_t block = (i * P / (P + 1) + B - B / 3) / B;
            llr[i] = (coded[i] ? -1.f : 1.f) + (float)(block / 2 % 2 ? level[rate][2] : 0.2) * nd(rng);
        }
        const float scale = fast8 ? 14.f : 22.f;
        const int limit = fast8 ? dect2::fecp::kViterbi8Max : 127;
        std::vector<int8_t> soft, sent(llr.size());
        Viterbi::depuncture(llr.data(), llr.size(), rate, 0, soft, scale, limit);
        soft.resize(2 * steps);
        Viterbi::quantise(llr.data(), llr.size(), scale, sent.data(), limit);
        std::vector<uint8_t> exact, part;
        Viterbi::decode(soft, exact, 1, nullptr, fast8);
        CleanViterbi c;
        if (shared) c.shareLong(4, fast8);
        long differ = 0, wrong = 0;
        for (size_t b = 0; b + 1 < blocks; b++) {
            const size_t lo = b ? b * B - 840 : 0, from = b ? 840 - L : 0, to = (b + 1) * B - lo - L;
            long m = 0, agree = 0;
            c.decode(sent.data() + lo / P * (P + 1), ((b + 1) * B - lo) / P * (P + 1), rate, from, to, part, &m);
            for (size_t i = from; i < to; i++) {
                const size_t at = lo + i;
                const uint8_t u = part[(i - from) / 8] >> (7 - (i - from) % 8) & 1;
                differ += u != exact[at];
                wrong += u != bits[at];
                if (at < 6) continue;
                const int both = exact[at] ^ exact[at - 2] ^ exact[at - 3] ^ exact[at - 6];
                agree += (both ^ exact[at - 1] ? -soft[2 * at] : soft[2 * at]) + (both ^ exact[at - 5] ? -soft[2 * at + 1] : soft[2 * at + 1]);
            }
            if (std::fabs((double)(m - agree)) > 0.005 * (double)agree) { printf("FAIL: block %zu: metric %ld, the full decoder's path %ld\n", b, m, agree); fails++; }
        }
        printf("rate %d, changing signal%s: %ld wrong bits, %ld differ from the full decoder\n", rate, shared ? ", shared" : "", wrong, differ);
        // (the full decoder is cut into pieces too, at other places: next to those the two may choose another path of the same worth)
        if (differ > 40) { printf("FAIL: not the full decoder's bits\n"); fails++; }
        if (!wrong) { printf("FAIL: the bad blocks are not bad\n"); fails++; }
    }
    return fails ? 1 : 0;
}
