// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a Reed-Solomon word without errors costs, which is nearly every word of a signal that decodes well: DVB-T / S / C and ISDB (204,188) and
// ATSC (207,187), against a chain of dependent products timed in the same program. The J.83B (128,122) word, against one with three errors.
#include "dect2/dvbc/j83b.h"
#include "dect2/fec/fec_proto.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cstring>
using namespace dect2;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    const double t0 = processCpuSecs();
    double n = 0, t = t0;
    while (t - t0 < 0.3) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) * 1e9 / n;
}

static double wordNs(int (*decode)(uint8_t*), uint8_t* word) {
    double best = 1e18;
    int bad = 0;
    for (int run = 0; run < 5; run++) {
        const double t0 = processCpuSecs();
        double n = 0, t = t0;
        while (t - t0 < 0.1) {
            for (int i = 0; i < 20000; i++) bad += decode(word) != 0;
            n += 20000;
            t = processCpuSecs();
        }
        best = std::min(best, (t - t0) * 1e9 / n);
    }
    CHECK(bad == 0, "the clean word was not taken as clean %d times", bad);
    return best;
}

// a word with 8 wrong bytes, the most the code corrects: damaged again before each go
static double damagedNs(const uint8_t* word) {
    double best = 1e18;
    int bad = 0;
    for (int run = 0; run < 5; run++) {
        const double t0 = processCpuSecs();
        double n = 0, t = t0;
        while (t - t0 < 0.1) {
            for (int i = 0; i < 5000; i++) {
                uint8_t w[204];
                std::copy(word, word + 204, w);
                for (int e = 0; e < 8; e++) w[3 + 25 * e] ^= (uint8_t)(i | 1);
                bad += fecp::rs204Decode(w) != 8;
            }
            n += 5000;
            t = processCpuSecs();
        }
        best = std::min(best, (t - t0) * 1e9 / n);
    }
    CHECK(bad == 0, "a word with 8 errors was not corrected %d times", bad);
    return best;
}

// three wrong symbols, the most this code corrects; decoded in a copy, so every call does the whole correction
static uint8_t three128[128];
static int decodeDamaged(uint8_t*) {
    uint8_t w[128];
    std::memcpy(w, three128, 128);
    return j83b::rsDecode(w) != 3;
}

int main() {
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    uint8_t data[188], w204[204], w207[207];
    for (int i = 0; i < 188; i++) data[i] = (uint8_t)(i * 37 + 1);
    fecp::rs204Encode(data, w204);
    fecp::rs207Encode(data, w207);
    const double chain = chainNs(), a = wordNs(fecp::rs204Decode, w204), b = wordNs(fecp::rs207Decode, w207);
    printf("chain %.2f ns, clean word: (204,188) %.0f ns = %.0f products, (207,187) %.0f ns = %.0f products\n", chain, a, a / chain, b, b / chain);
    CHECK(a / chain < 450 * room, "a clean (204,188) word costs %.0f products", a / chain);
    CHECK(b / chain < 500 * room, "a clean (207,187) word costs %.0f products", b / chain);
    // the same on every machine: 0.23 when a clean word took all the syndromes byte by byte, 0.07 now
    const double damaged = damagedNs(w204);
    printf("a word with 8 errors %.0f ns, a clean one %.2f of it\n", damaged, a / damaged);
    CHECK(a < 0.14 * damaged, "a clean (204,188) word costs %.2f of one with 8 errors", a / damaged);

    uint8_t w128[128];
    for (int i = 0; i < 122; i++) w128[i] = (uint8_t)((i * 37 + 1) & 127);
    j83b::rsEncode(w128);
    std::memcpy(three128, w128, 128);
    three128[5] ^= 1; three128[60] ^= 40; three128[110] ^= 127;
    const double clean = wordNs(j83b::rsDecode, w128), three = wordNs(decodeDamaged, three128);
    printf("J.83B (128,122): clean word %.0f ns, three errors %.0f ns, ratio %.3f\n", clean, three, clean / three);
    CHECK(clean / three < 0.18, "a clean J.83B word costs %.2f of one with three errors", clean / three);
    return fails ? 1 : 0;
}
