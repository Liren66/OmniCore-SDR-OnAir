// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The start of the ATSC receiver, over twelve places in the field: the first good packets come with the second field sync (24 to 48 ms after the
// start, plus the block it is in), and nothing is lost from then on. A start with a wide pilot loop, or one that throws the first field away, takes
// 25 ms more. Counted in samples, not in time.
#include "dect2/atsc/atsc.h"
#include "dect2/atsc/atsc_gen.h"
#include "dect2/atsc/atsc_rx.h"
#include "dect2/dvbt/dvbt_gen.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <vector>
using namespace dect2;

int main() {
    const double rate = 8e6;
    const size_t blk = 8192, total = (size_t)(0.1 * rate);
    std::vector<double> first;
    long bad = 0;
    for (int s = 0; s < 12; s++) {
        atsc::ChannelConfig cc;
        cc.snrDb = 20; cc.cfoHz = -30000.0 + 5000.0 * s;
        atsc::Generator g(dvbt::testTsSource(), cc, rate, (unsigned)s + 1);
        const size_t skip = (size_t)(rate * 0.0484 * std::fmod(s * 0.618034, 1.0));
        std::vector<cf32> x;
        while (x.size() < skip + total) g.generate(1 << 15, x);
        AtscReceiver rx;
        std::mutex m;
        size_t fed = 0;
        double at = 1.0;
        rx.setBlocking(true);
        rx.setPacketCallback([&](const uint8_t* q, size_t n, double) {
            std::lock_guard<std::mutex> l(m);
            for (size_t i = 0; i < n; i++) { if (q[188 * i + 1] & 0x80) bad++; else at = std::min(at, (double)fed / rate); }
        });
        rx.configure(rate);
        for (size_t i = 0; i < total; i += blk) {
            { std::lock_guard<std::mutex> l(m); fed = i + blk; }
            rx.feed(&x[skip + i], std::min(blk, total - i));
            rx.flush();
        }
        first.push_back(1e3 * at);
    }
    std::sort(first.begin(), first.end());
    printf("first packet after %.0f to %.0f ms, median %.0f ms; %ld bad packets\n", first.front(), first.back(), first[6], bad);
    const bool ok = first[6] < 48.0 && first.back() < 58.0 && bad <= 10;
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
