// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTMB in a 6 MHz channel (Cuba, the American 6 MHz raster): the same signal at 5.67 Msym/s instead of 7.56. The receiver set to 6 MHz
// decodes it at several radio rates, including 6 Msps that an 8 MHz channel could not use; set to 8 MHz it finds nothing, and the 8 MHz
// channel still works as before.
#include "dect2/dtmb/dtmb_testkit.h"
#include <cstdio>

using namespace dect2;
using namespace dect2::dtmb;

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL line %d: %s  ", __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)

static kit::Result go(const char* name, double bwSignal, double bwRx, double rate, Header h, Mapping m, Rate rt, bool autoWidth = false, double seconds = 3.0) {
    kit::Scenario o;
    o.sc = kit::makeSignal(h, m, rt, false, rate, 30);
    o.sc.symbolRate = symbolRateFor(bwSignal);
    o.rxBwMhz = bwRx;
    o.seconds = seconds;
    o.autoWidth = autoWidth;
    o.threads = 0;   // deterministic
    const kit::Result r = kit::run(o);
    printf("  %-40s first packet %.2f s, %llu good, %llu wrong, state %d, %.2f Mbit/s\n", name, r.firstGoodSec, (unsigned long long)r.good, (unsigned long long)r.wrong,
           r.tel.state, netBitrate(h, {m, rt, false}, o.sc.symbolRate) / 1e6);
    return r;
}

int main() {
    CHECK(std::fabs(symbolRateFor(6) - 5.67e6) < 1, "6 MHz: %.0f sym/s", symbolRateFor(6));
    CHECK(symbolRateFor(8) == kSymbolRate && symbolRateFor(0) == kSymbolRate, "8 MHz and unknown: 7.56 Msym/s");
    // a 6 MHz channel at 10, 8 and 6 Msps
    for (double rate : {10e6, 8e6, 6e6}) {
        char n[64]; snprintf(n, sizeof n, "6 MHz, PN945 64QAM 0.6 at %.0f Msps", rate / 1e6);
        const kit::Result r = go(n, 6, 6, rate, Header::Pn945, Mapping::Qam64, Rate::R06);
        CHECK(r.firstGoodSec >= 0 && r.firstGoodSec < 2.0 && r.good > 1000 && r.wrong == 0, "%s: first %.2f s, %llu good, %llu wrong", n, r.firstGoodSec, (unsigned long long)r.good, (unsigned long long)r.wrong);
    }
    {
        const kit::Result r = go("6 MHz, PN420 16QAM 0.8 at 10 Msps", 6, 6, 10e6, Header::Pn420, Mapping::Qam16, Rate::R08);
        CHECK(r.good > 1000 && r.wrong == 0, "PN420 16QAM in 6 MHz: %llu good, %llu wrong", (unsigned long long)r.good, (unsigned long long)r.wrong);
    }
    {   // the receiver left at 8 MHz does not decode a 6 MHz channel (what the user saw), nor the other way round
        const kit::Result r = go("6 MHz signal, receiver at 8 MHz", 6, 8, 10e6, Header::Pn945, Mapping::Qam64, Rate::R06);
        CHECK(r.good == 0, "a 6 MHz signal decoded at 8 MHz: %llu packets", (unsigned long long)r.good);
        const kit::Result r2 = go("8 MHz signal, receiver at 6 MHz", 8, 6, 10e6, Header::Pn945, Mapping::Qam64, Rate::R06);
        CHECK(r2.good == 0, "an 8 MHz signal decoded at 6 MHz: %llu packets", (unsigned long long)r2.good);
    }
    {
        const kit::Result r = go("8 MHz, PN945 64QAM 0.6 at 10 Msps", 8, 8, 10e6, Header::Pn945, Mapping::Qam64, Rate::R06);
        CHECK(r.good > 1000 && r.wrong == 0, "8 MHz: %llu good", (unsigned long long)r.good);
    }
    // #864: Auto (starting at 8 MHz) finds a 6 MHz channel in a capture slower than 8.5 Msps (an IQ file at 6.4 or 8 Msps), and still
    // finds 8 MHz channels at 10 Msps
    for (double rate : {6.4e6, 8e6, 10e6}) {
        char n[64]; snprintf(n, sizeof n, "Auto: 6 MHz channel at %.1f Msps", rate / 1e6);
        const kit::Result r = go(n, 6, 8, rate, Header::Pn945, Mapping::Qam64, Rate::R06, true, 5.0);
        CHECK(r.good > 500 && r.wrong == 0 && r.tel.autoWidthMhz == 6, "%s: %llu good, %llu wrong, width %.0f", n, (unsigned long long)r.good, (unsigned long long)r.wrong, r.tel.autoWidthMhz);
    }
    {
        const kit::Result r = go("Auto: 8 MHz channel at 10 Msps", 8, 8, 10e6, Header::Pn945, Mapping::Qam64, Rate::R06, true);
        CHECK(r.good > 1000 && r.wrong == 0, "Auto, 8 MHz: %llu good", (unsigned long long)r.good);
    }
    {   // 6 Msps is too slow for an 8 MHz channel
        DtmbReceiver rx;
        rx.configure(6e6, 8);
        CHECK(!rx.ready(), "an 8 MHz channel at 6 Msps should be refused");
        rx.configure(6e6, 6);
        CHECK(rx.ready(), "a 6 MHz channel at 6 Msps should work");
    }
    {   // high-SNR 6 MHz / 8 MHz signals started at the wrong width must switch via auto width and decode cleanly (#864)
        using namespace dect2::dtmb;
        using namespace dect2::dtmb::kit;
        struct AutoRes { double width; int state; uint64_t good; uint64_t wrong; };
        auto runAuto = [&](double bwMhz, double startBwMhz) -> AutoRes {
            constexpr double kRate = 10e6;
            constexpr uint32_t kSeed = 99;
            SignalConfig sc = makeSignal(Header::Pn945, Mapping::Qam64, Rate::R06, false, kRate, 38.0);
            sc.symbolRate = symbolRateFor(bwMhz);
            Signal sig(sc, testPacketSource(kSeed));
            DtmbReceiver rx;
            rx.configure(kRate, startBwMhz);
            rx.setDecoderThreads(0);
            rx.setAutoWidth(true);
            uint64_t good = 0, wrong = 0;
            rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
                for (size_t i = 0; i < n; i++) {
                    uint32_t num = 0xFFFFFFFFu;
                    if (checkTestPacket(p + i * 188, kSeed, &num)) good++;
                    else wrong++;
                }
            });
            std::vector<cf32> buf(40000);
            const size_t total = (size_t)(2.5 * kRate);
            DtmbTelemetry tel;
            uint64_t seq = 0;
            for (size_t i = 0; i < total; i += buf.size()) {
                sig.generate(buf.data(), buf.size());
                rx.feed(buf.data(), buf.size());
                DtmbTelemetry nt;
                if (rx.telemetry(nt, seq)) { seq = nt.seq; tel = nt; }
            }
            rx.flush();
            rx.telemetry(tel, 0);
            return {tel.autoWidthMhz, tel.state, good, wrong};
        };
        const auto [w6, st6, g6, bad6] = runAuto(6.0, 8.0);
        printf("  auto width 6 MHz @ 38 dB SNR: width=%.0f state=%d good=%llu wrong=%llu\n",
               w6, st6, (unsigned long long)g6, (unsigned long long)bad6);
        CHECK(w6 == 6.0 && st6 >= 1, "high-SNR 6 MHz signal must auto-detect 6 MHz");
        CHECK(g6 > 1000 && bad6 == 0, "6 MHz auto-width must decode > 1000 clean packets");

        const auto [w8, st8, g8, bad8] = runAuto(8.0, 6.0);
        printf("  auto width 8 MHz @ 38 dB SNR: width=%.0f state=%d good=%llu wrong=%llu\n",
               w8, st8, (unsigned long long)g8, (unsigned long long)bad8);
        CHECK(w8 == 8.0 && st8 >= 1 && g8 > 1000 && bad8 == 0, "high-SNR 8 MHz signal must auto-detect 8 MHz and decode cleanly");
    }
    printf(failures ? "dtmb bw6: FAILED\n" : "dtmb bw6: ok\n");
    return failures ? 1 : 0;
}
