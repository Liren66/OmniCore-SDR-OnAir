// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CMMB (16-QAM, LDPC 3/4) under echoes and movement: the channel used to be one average over the slot of 25 ms, interpolated in magnitude and
// phase, with the window on the strongest path. Any strong or moving echo stopped it.
#include "dect2/cmmb/cmmb_gen.h"
#include "dect2/cmmb/cmmb_rx.h"
#include "../common/echo.h"
#include <cstdio>
using namespace dect2; using namespace dect2::cmmb;

int main() {
    int fails = 0;
    struct Case { const char* name; std::vector<echo::Path> paths; };
    const Case cases[] = {
        {"no echo", {}},
        {"equal echo at half the cyclic prefix", {{256, 0, 0}}},
        {"-1 dB path at -0.9 of it", {{-460, -1, 0}}},
        {"the same with a phase that spoils the slot information", {{-460, -1, 0, 0.7}}},
        {"-3 dB echo turning at 40 Hz", {{256, -3, 40}}},
        {"-10 dB echo at one and a half prefixes", {{768, -10, 0}}},
        {"-10 dB path as early", {{-768, -10, 0}}},
    };
    SignalConfig sc; sc.rate = 10e6; sc.snrDb = 200; sc.tx.mod = Modulation::Qam16; sc.tx.rate = LdpcRate::ThreeQuarters; sc.tx.rs = RsCode::R224;
    std::vector<cf32> x(5000000); Signal(sc, testPacketSource(1)).generate(x.data(), x.size());
    for (const Case& c : cases) {
        const std::vector<cf32> y = echo::apply(x, c.paths, sc.rate, 18);
        CmmbReceiver rx; rx.configure(sc.rate, 8.0); rx.setConfig(sc.tx); rx.setDecoderThreads(0); rx.setLossless(true);
        long good = 0;
        rx.setPacketCallback([&](const uint8_t* q, size_t n, double) { for (size_t i = 0; i < n; i++) { uint32_t k = 0xFFFFFFFFu; good += checkTestPacket(q + i * 188, 1, &k); } });
        for (size_t i = 0; i < y.size(); i += 50000) rx.feed(&y[i], std::min<size_t>(50000, y.size() - i));
        rx.flush();
        Telemetry t; rx.telemetry(t, 0);
        const bool ok = good > 1000 && t.blocksBad == 0;
        std::printf("%s  %s: %ld good packets, blocks %llu good %llu bad\n", ok ? "ok  " : "FAIL", c.name, good, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad); fails += !ok;
    }
    // QPSK at its threshold with echoes that turn at 20 and -14 Hz: the average in time has to be as short as this movement asks for, which shows
    // in the errors of the pilots by less than half a percent. An average over the whole slot loses about 60 more of the 720 code words of a run.
    {
        sc.tx.mod = Modulation::Qpsk; sc.tx.rate = LdpcRate::Half;
        unsigned long long ok = 0;
        for (uint32_t seed = 1; seed <= 3; seed++) {
            sc.seed = seed; x.resize(6000000); Signal(sc, testPacketSource(seed)).generate(x.data(), x.size());
            const std::vector<cf32> y = echo::apply(x, {{60, -3, 20, 1.0 * seed}, {150, -6, -14, 2.0 * seed}}, sc.rate, 2);
            CmmbReceiver rx; rx.configure(sc.rate, 8.0); rx.setConfig(sc.tx); rx.setDecoderThreads(0); rx.setLossless(true);
            for (size_t i = 0; i < y.size(); i += 50000) rx.feed(&y[i], std::min<size_t>(50000, y.size() - i));
            rx.flush();
            Telemetry t; rx.telemetry(t, 0); ok += t.blocksOk;
        }
        const bool enough = ok >= 1360;
        std::printf("%s  QPSK at the threshold, echoes turning at 20 Hz: %llu good code words\n", enough ? "ok  " : "FAIL", ok); fails += !enough;
    }
    std::printf(fails ? "cmmb_echo: %d FAILED\n" : "cmmb_echo: all passed\n", fails);
    return fails ? 1 : 0;
}
