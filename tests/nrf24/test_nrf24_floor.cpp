// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The noise floor of the nRF24 burst detector: samples lost by the radio (zeros), a carrier that comes on inside the channel and impulses must not
// keep the receiver in one endless burst.
#include "dect2/nrf24/nrf24_gen.h"
#include "dect2/nrf24/nrf24_rx.h"
#include "dect2/nrf24/nrf24_tel.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>
using namespace dect2;

static constexpr double kRate = 8e6, kSec = 1.0;

static unsigned long long frames(const std::vector<cf32>& x) {
    Nrf24Receiver rx;
    rx.configure(kRate);
    rx.setSignalOffset(-1.5e6);
    for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
    rx.flush();
    Nrf24Telemetry t;
    rx.telemetry(t, 0);
    return t.blocksOk;
}

int main() {
    Nrf24GenConfig c;
    c.rate = kRate; c.dialOffsetHz = -1.5e6; c.ebn0Db = 25; c.frames = nrf24TestFrames(0); c.seed = 3;
    std::vector<cf32> plain((size_t)(kSec * kRate));
    Nrf24Generator(c).generate(plain.data(), plain.size());
    const unsigned long long all = frames(plain);
    CHECK(all > 400, "%llu frames without any disturbance", all);

    std::vector<cf32> x = plain;   // 1 ms lost every 50 ms
    for (size_t i = 200000; i + 8000 < x.size(); i += 400000) std::fill(x.begin() + (ptrdiff_t)i, x.begin() + (ptrdiff_t)i + 8000, cf32(0, 0));
    const unsigned long long lost = frames(x);
    CHECK(lost > all * 9 / 10, "%llu of %llu frames with gaps of zeros", lost, all);

    x = plain;                     // a carrier 100 kHz beside the channel's centre, 17 dB under the frames, on after 0.1 s
    for (size_t i = 800000; i < x.size(); i++) x[i] += std::polar(0.057f, (float)std::fmod(-2 * 3.14159265358979 * 1.4e6 / kRate * (double)i, 6.28318530717959));
    const unsigned long long carrier = frames(x);
    CHECK(carrier > all * 8 / 10, "%llu of %llu frames after a carrier came on", carrier, all);

    x = plain;                     // an impulse 30 dB over the frames every 7 ms
    for (size_t i = 50000; i < x.size(); i += 56000) x[i] += cf32(12, 0);
    const unsigned long long hit = frames(x);
    CHECK(hit > all * 8 / 10, "%llu of %llu frames with impulses", hit, all);
    printf("  %llu frames; %llu with gaps, %llu with a carrier, %llu with impulses\n", all, lost, carrier, hit);
    return testSummary("nrf24 floor");
}
