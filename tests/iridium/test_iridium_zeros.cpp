// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Samples a radio lost reach the Iridium receiver as zeros. They must not teach the noise floor a level of nothing: the noise after the gap
// would then look like hundreds of bursts, and the real ones would be lost among them.
#include "dect2/iridium/iridium_testkit.h"
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::iridiumtest;

int main() {
    SceneOpts so;
    so.rate = 2e6; so.secs = 2.4; so.esn0Db = 20; so.perSec = 60; so.uplinkFrac = 0.2;
    const float sigma = 0.05f;
    const double gap0 = 1.0, gap1 = 1.3;   // seconds
    std::vector<IridiumTestBurst> bursts;
    for (const IridiumTestBurst& b : makeScene(so, sigma)) if (b.startSec < gap0 - 0.05 || b.startSec > gap1 + 0.005) bursts.push_back(b);
    IridiumReceiver rx;
    rx.configure(so.rate);
    rx.setCenterMhz(1622);
    rx.setOffline(true);
    std::vector<Got> got;
    rx.setBurstCallback([&](const IridiumBurstBits& b, const IridiumFrame& f) { Got g; g.bits = b; g.type = f.type; got.push_back(g); });
    IridiumBurstPlayer player(so.rate);
    for (const IridiumTestBurst& b : bursts) player.add(b);
    genutil::NoiseSource noise(11);
    std::vector<cf32> x(8192);
    size_t at = 0;
    for (; at < (size_t)(so.secs * so.rate); at += x.size()) {
        std::fill(x.begin(), x.end(), cf32(0, 0));
        player.render(x.data(), x.size());
        noise.add(x.data(), x.size(), sigma);
        for (size_t i = 0; i < x.size(); i++) if (at + i >= (size_t)(gap0 * so.rate) && at + i < (size_t)(gap1 * so.rate)) x[i] = cf32(0, 0);
        rx.feed(x.data(), x.size());
    }
    rx.flush();
    rx.setBurstCallback(nullptr);
    IridiumTelemetry tel;
    rx.telemetry(tel, 0);
    const Match m = match(bursts, got, 1622e6);
    printf("  %d of %d bursts exact, %llu found by the detector\n", m.exact, m.sent, (unsigned long long)tel.bursts);
    CHECK(m.sent > 80 && m.exact >= 0.97 * m.sent && m.extra == 0, "%d of %d bursts exact, %d more", m.exact, m.sent, m.extra);
    CHECK(tel.bursts <= 1.5 * m.sent + 5, "%llu bursts found, %d sent", (unsigned long long)tel.bursts, m.sent);
    return testSummary("iridium zeros");
}
