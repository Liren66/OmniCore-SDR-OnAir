// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The search for the start of a DSM packet with one look for all 40 codes finds exactly what 40 searches with findSync() find: weak and strong
// packets, any carrier offset, whole and broken numbers of samples a chip, and noise.
#include "dect2/rclink/rc_fsk.h"
#include "dect2/rclink/rc_proto.h"
#include "../common/test_util.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2::rclink;

int main() {
    int found = 0, other = 0, edge = 0;
    for (int seed = 0; seed < 360; seed++) {
        std::mt19937 g((unsigned)seed);
        const auto uni = [&] { return (double)(g() % 100000) / 100000 - 0.5; };
        const double sps = seed % 4 == 0 ? 4.0 : seed % 4 == 1 ? 4.096 : seed % 4 == 2 ? 5.0 : 25.0 / 6;
        const double offset = 1.6 * uni(), level = 0.39, noise = 0.2 + 0.1 * (seed % 12);
        const int row = (int)(g() % 5), col = (int)(g() % 8);
        const uint64_t sop = dsmCodes(row, col).sop;
        std::vector<float> d((size_t)(500 * sps));
        for (float& v : d) { double s = 0; for (int k = 0; k < 6; k++) s += uni(); v = (float)(noise * 1.41 * s); }
        if (seed % 10) {
            const double from = (60 + 100 * (uni() + 0.5)) * sps;
            for (size_t i = 0; i < d.size(); i++) {
                const double c = ((double)i - from) / sps;
                if (c < 0) continue;
                const int k = (int)c;
                const bool one = k < 128 ? ((sop >> (k & 63) & 1) != 0) != (k >= 64) : (g() & 1);
                d[i] += (float)(offset + (one ? level : -level));
            }
        }
        SyncHit want;
        int wr = -1, wc = -1;
        for (int r = 0; r < 5; r++) for (int c = 0; c < 8; c++) {
            const uint64_t s = dsmCodes(r, c).sop;
            std::vector<uint8_t> pat;
            for (int j = 0; j < 128; j++) pat.push_back((uint8_t)((s >> (j & 63) & 1) ^ (j >= 64)));
            const SyncHit h = findSync(d, sps, pat, 16, false);
            if (h.found && (!want.found || h.errors < want.errors)) { want = h; wr = r; wc = c; }
        }
        int r = -1, c = -1;
        const SyncHit got = findDsmSop(d, sps, 16, &r, &c);
        if (want.found) { found++; edge += want.errors > 8; }
        const bool same = got.found == want.found && (!got.found || (r == wr && c == wc && got.errors == want.errors && got.position == want.position && std::fabs(got.offset - want.offset) < 1e-9));
        if (!same) { other++; printf("seed %d: found %d %d, errors %d %d\n", seed, want.found, got.found, want.errors, got.errors); }
    }
    printf("%d found, %d of them with more than 8 errors, %d differ\n", found, edge, other);
    CHECK(other == 0, "%d differ", other);
    CHECK(found >= 100 && edge >= 8, "only %d found, %d weak", found, edge);
    return testSummary("rclink dsm sop");
}
