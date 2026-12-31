// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The work of the SBAS receiver, counted: with a geostationary satellite locked the search for the others is a narrow one; and looking for a
// narrow line in fewer frames neither changes a clean band nor lets a carrier through.
#include "dect2/common/stable_random.h"
#include "dect2/gnss/gnss_front.h"
#include "dect2/gnss/gnss_rx.h"
#include "dect2/sbas/sbas_engine.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;

static std::vector<cf32> noiseTable() {
    std::mt19937 rng(3);
    dect2::normal_distribution<float> g(0.f, 0.1f);
    std::vector<cf32> v(1 << 21);
    for (cf32& x : v) { const float a = g(rng); x = cf32(a, g(rng)); }
    return v;
}

// search work (transforms of a code period) for each second of signal, seconds 3 to 9
static double searchWork(size_t& sats) {
    const double rate = 4e6;
    auto syn = makeSbasSynth(SynthConfig(), rate);
    GnssReceiver rx;
    rx.configure(rate);
    rx.setSystems(gnssSystemBit(GnssSbas));
    rx.setClockCompare(false);
    rx.setCenterMhz(1575.42);
    std::vector<cf32> x(64000);
    uint64_t from = 0;
    for (int i = 0; i < 9 * 62; i++) {
        if (i == 3 * 62) from = rx.workUnitsUsed();
        syn->generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
    }
    GnssTelemetry t;
    rx.telemetry(t, 0);
    sats = t.channels.size();
    return (double)(rx.workUnitsUsed() - from) / (6 * 62 * 0.016);
}

static double diffPower(const std::vector<cf32>& in, double& power, uint64_t& cutAll, uint64_t& cutSparse) {
    GnssBand a, b;
    a.init(4e6, 0, 4.096e6, 1 << 22); b.init(4e6, 0, 4.096e6, 1 << 22);
    b.setSparseExcision(true);
    a.process(in.data(), in.size()); b.process(in.data(), in.size());
    double d = 0;
    power = 0;
    for (int64_t i = 0; i < a.end(); i++) { d += std::norm(*a.at(i) - *b.at(i)); power += std::norm(*a.at(i)); }
    cutAll = a.excisedBins; cutSparse = b.excisedBins;
    return d;
}

int main() {
    const std::vector<cf32> noise = noiseTable();
    double p = 0;
    uint64_t all = 0, sparse = 0;
    std::vector<cf32> x(noise.begin(), noise.begin() + 1200000);
    const double clean = diffPower(x, p, all, sparse);
    CHECK(clean <= 1e-3 * p, "noise: the band differs by %.2g of its power", clean / p);
    for (size_t i = 400000; i < x.size(); i++) x[i] += std::polar(0.5f, (float)(i % 40) * 0.4712389f);   // 300 kHz
    const double line = diffPower(x, p, all, sparse);
    CHECK(all > 1000 && sparse + 40 >= all, "a carrier: %llu bins cut, %llu when every frame is looked at", (unsigned long long)sparse, (unsigned long long)all);
    CHECK(line <= 0.05 * p, "a carrier: the band differs by %.2g of its power", line / p);

    size_t sats = 0;
    const double work = searchWork(sats);
    printf("  %zu satellites; the search does %.0f transforms a second\n", sats, work);
    CHECK(sats == 3, "%zu of three satellites found", sats);
    CHECK(work < 7500, "the search does %.0f transforms a second with satellites tracked", work);   // 5650; 10000 with the window of GPS
    return testSummary("sbas work");
}
