// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The ATSC receiver after 50 ms without a signal, on a start (one of forty) where the first lock after the gap did not last: the echo equaliser learnt a
// response in it that did not fit the next lock, 3 symbols beside it, and kept it for ever with every packet damaged, because the decoded path is close
// to any field, also to a wrong one. Such a response must go after one field.
#include "dect2/atsc/atsc.h"
#include "dect2/atsc/atsc_gen.h"
#include "dect2/atsc/atsc_rx.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <random>
#include <vector>
using namespace dect2;

int main() {
    const double rate = 8e6;
    const unsigned seed = 15;
    const size_t blk = 8192, total = (size_t)(1.6 * rate), gap = (size_t)rate, skip = (size_t)(rate * 0.0484 * std::fmod(seed * 0.618034, 1.0));
    auto count = std::make_shared<uint32_t>(0);
    auto rnd = std::make_shared<std::mt19937>(seed);
    auto packets = [=](uint8_t* p) {
        const uint32_t i = (*count)++;
        p[0] = 0x47; p[1] = 1; p[2] = 1; p[3] = (uint8_t)(0x10 | (i & 15));
        for (int k = 0; k < 4; k++) p[4 + k] = (uint8_t)(i >> (24 - 8 * k));
        for (int k = 8; k < 188; k++) p[k] = (uint8_t)(*rnd)();
    };
    atsc::ChannelConfig cc;
    cc.snrDb = 18;
    atsc::Generator g(packets, cc, rate, seed);
    std::vector<cf32> x;
    x.reserve(skip + total + 1500000);
    while (x.size() < skip + total) g.generate(1 << 15, x);
    x.erase(x.begin(), x.begin() + (std::ptrdiff_t)skip);
    x.resize(total);
    std::mt19937 rng(seed + 100);
    dect2::normal_distribution<float> nd(0.f, 1.f);
    for (size_t i = gap; i < gap + (size_t)(0.05 * rate); i++) x[i] = 0.604143322f * cf32(nd(rng), nd(rng));
    AtscReceiver rx;
    std::mutex m;
    size_t fed = 0;
    long before = 0, good = 0, bad = 0;
    rx.setBlocking(true);
    rx.setPacketCallback([&](const uint8_t* q, size_t n, double) {
        std::lock_guard<std::mutex> l(m);
        for (size_t i = 0; i < n; i++) { const bool b = (q[188 * i + 1] & 0x80) != 0; if (fed <= gap) before += !b; else if (fed > total - (size_t)(0.3 * rate)) (b ? bad : good)++; }
    });
    rx.configure(rate);
    for (size_t i = 0; i < total; i += blk) {
        { std::lock_guard<std::mutex> l(m); fed = i + blk; }
        rx.feed(&x[i], std::min(blk, total - i));
        rx.flush();
    }
    const bool ok = before > 10000 && good > 3000 && bad < 100;
    printf("%ld good packets before the gap; in the last 0.3 s %ld good, %ld bad\n%s\n", before, good, bad, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
