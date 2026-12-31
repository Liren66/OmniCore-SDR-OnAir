// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weak bursts: the second look of the demodulator reads some the quick one misses, and the detector cuts a weak burst out with its whole
// preamble although it sees it late.
#include "dect2/iridium/iridium_testkit.h"
#include "../common/test_util.h"
#include <random>
using namespace dect2;
using namespace dect2::iridiumtest;

static void secondLook() {
    const double rate = 2e6, es = 5;
    const float sigma = 0.05f;
    iridium::BurstDemod dem;
    dem.configure(rate);
    std::mt19937 g(5);
    genutil::NoiseSource noise(5);
    int sent = 0, quick = 0, both = 0;
    for (; sent < 3000; sent++) {
        IridiumTestBurst b;
        b.preamble = iridium::kPreambleShort;
        b.bits.resize(200);
        for (auto& x : b.bits) x = (uint8_t)(g() & 1);
        b.startSec = 4e-4 + (g() % 200) * 1e-6;
        b.freqHz = (double)(g() % 1000000) - 5e5;
        b.phase = (g() % 6283) / 1000.0;
        b.amplitude = (float)(sigma * std::sqrt(std::pow(10.0, es / 10) * iridium::kSymbolRate * 2 / rate));
        std::vector<cf32> x((size_t)(6.5e-3 * rate), cf32(0, 0));
        IridiumBurstPlayer pl(rate);
        pl.add(b);
        pl.render(x.data(), x.size());
        noise.add(x.data(), x.size(), sigma);
        const double err = (double)(g() % 3000) - 1500;
        const auto right = [&](const iridium::DemodResult& d) { return d.uwOk && d.downlink && std::fabs(d.freqHz - b.freqHz) < 3e3; };
        iridium::DemodResult d;
        CHECK(dem.load(x.data(), x.size(), b.freqHz + err), "too short");
        dem.run(iridium::kMaxSymbolsNormal, d, false);
        quick += right(d);
        dem.run(iridium::kMaxSymbolsNormal, d);
        both += right(d);
    }
    printf("  demodulator, %.1f dB: %d of %d found by the quick look, %d with the second\n", es, quick, sent, both);
    CHECK(both >= quick + 20, "the second look found %d more", both - quick);
}

static void wholePreamble() {
    SceneOpts so;
    so.rate = 2e6; so.secs = 8; so.esn0Db = 9.5; so.perSec = 100; so.uplinkFrac = 1; so.dopplerMax = 38e3; so.dopplerRate = 350; so.seed = 77;
    RunOpts ro;
    const auto bursts = makeScene(so, ro.noiseSigma);
    IridiumReceiver rx;
    const RunResult r = runScene(bursts, so.rate, so.secs, ro, &rx);
    const Match m = match(bursts, r.got, ro.centerMhz * 1e6);
    printf("  uplink, %.1f dB: %d of %d found, %d exact, %d more\n", so.esn0Db, m.found, m.sent, m.exact, m.extra);
    CHECK(m.sent > 500 && m.found >= 0.915 * m.sent, "%d of %d weak uplink bursts found", m.found, m.sent);
}

int main() {
    secondLook();
    wholePreamble();
    return testSummary("iridium weak bursts");
}
