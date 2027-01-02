// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receiver takes the bodies of the frames on a thread of their own (#1004). The packets must be the same, byte for byte, as with everything on
// the calling thread, through echoes, lost samples and a stretch of zeros; and a signal that changes its mode under the lock must be followed.
#include "dect2/dtmb/dtmb_gen.h"
#include "dect2/dtmb/dtmb_rx.h"
#include <cstdio>
#include <vector>
#include "../common/test_util.h"

using namespace dect2;
using namespace dect2::dtmb;

static std::vector<cf32> make(Mapping m, Header h, double secs, uint32_t seed) {
    SignalConfig sc;
    sc.rate = 10e6; sc.snrDb = 26; sc.seed = seed;
    sc.tx.header = h; sc.tx.profile.map = m; sc.tx.profile.rate = Rate::R06;
    sc.tx.phaseRotate = true;
    sc.echoes = {{10, 25}};
    Signal sig(sc, testPacketSource(seed));
    std::vector<cf32> x((size_t)(secs * sc.rate));
    sig.generate(x.data(), x.size());
    return x;
}

struct Run { std::vector<uint8_t> ts; uint64_t good[3] = {}, wrong = 0; DtmbTelemetry tel; };

static Run receive(const std::vector<cf32>& x, int threads) {
    Run r;
    DtmbReceiver rx;
    rx.configure(10e6, 8.0);
    rx.setComputeMode(0);
    rx.setLossless(true);
    rx.setDecoderThreads(threads);
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        r.ts.insert(r.ts.end(), p, p + n * 188);
        for (size_t i = 0; i < n; i++) {
            uint32_t a = 0xFFFFFFFFu, b = 0xFFFFFFFFu;
            if (checkTestPacket(p + i * 188, 1, &a)) r.good[1]++;
            else if (checkTestPacket(p + i * 188, 2, &b)) r.good[2]++;
            else r.wrong++;
        }
    });
    for (size_t i = 0; i < x.size(); i += 40000) {
        rx.feed(&x[i], std::min<size_t>(40000, x.size() - i));
        DtmbTelemetry t;
        if (rx.telemetry(t, r.tel.seq)) r.tel = t;
    }
    rx.flush();
    return r;
}

int main() {
    {   // the same packets
        std::vector<cf32> x = make(Mapping::Qam64, Header::Pn945, 1.6, 1);
        x.erase(x.begin() + 7000000, x.begin() + 7031234);            // samples lost
        std::fill(x.begin() + 11000000, x.begin() + 11020000, cf32(0, 0));   // zeros in their place
        const Run one = receive(x, 0);
        CHECK(one.good[1] > 8000 && one.wrong == 0, "on one thread: %llu packets, %llu wrong", (unsigned long long)one.good[1], (unsigned long long)one.wrong);
        for (int threads : {1, 3}) {
            const Run r = receive(x, threads);
            CHECK(r.ts == one.ts, "%d decoder threads: %zu packets, on one thread %zu", threads, r.ts.size() / 188, one.ts.size() / 188);
            CHECK(r.tel.siOk && r.tel.siScore > 0.5f && !r.tel.cells.empty() && r.tel.merDb > 15, "telemetry: si %d score %.2f, %zu cells, MER %.1f", r.tel.siOk, r.tel.siScore, r.tel.cells.size(), r.tel.merDb);
        }
    }
    {   // another mode under the same lock
        std::vector<cf32> x = make(Mapping::Qam64, Header::Pn945, 1.0, 1);
        const std::vector<cf32> y = make(Mapping::Qam16, Header::Pn945, 1.4, 2);
        x.insert(x.end(), y.begin(), y.end());
        const Run one = receive(x, 0), r = receive(x, 3);
        printf("  change of mode: %llu + %llu packets on one thread, %llu + %llu on several\n", (unsigned long long)one.good[1], (unsigned long long)one.good[2], (unsigned long long)r.good[1], (unsigned long long)r.good[2]);
        CHECK(one.good[2] > 1000 && r.good[2] * 100 >= one.good[2] * 90, "the second mode: %llu packets, on one thread %llu", (unsigned long long)r.good[2], (unsigned long long)one.good[2]);
        CHECK(r.wrong == 0 && r.tel.mapping == (int)Mapping::Qam16, "%llu wrong, mapping %d", (unsigned long long)r.wrong, r.tel.mapping);
    }
    return testSummary("dtmb split");
}
