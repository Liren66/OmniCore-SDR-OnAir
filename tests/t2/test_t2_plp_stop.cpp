// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Closing a DVB-T2 receiver ends its decoder thread whatever that thread is doing. The stop flag was once set without the lock: a worker
// just about to wait missed the wake-up and the destructor never returned (fuzz_rx_1 hung for 10 minutes on Windows).
#include "dect2/t2/t2plp.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
using namespace dect2;

int main() {
    using Clock = std::chrono::steady_clock;
    std::atomic<int> closed{0};
    std::thread([&] {   // the watchdog: 20 s without one decoder closed
        for (int last = -1;;) {
            std::this_thread::sleep_for(std::chrono::seconds(20));
            const int n = closed;
            if (n == last) { printf("FAIL: decoder %d was never closed\n", n + 1); fflush(stdout); std::_Exit(1); }
            last = n;
        }
    }).detach();
    const auto end = Clock::now() + std::chrono::seconds(3);
    for (int i = 0; Clock::now() < end; i++) {
        PlpDecoder* d = new PlpDecoder(1);
        const auto t = Clock::now() + std::chrono::nanoseconds((i * 37) % 30000);   // 0 .. 30 us: around the moment the worker starts to wait
        while (Clock::now() < t) {}
        delete d;
        closed = i + 1;
    }
    printf("t2 plp stop: %d decoders closed\n", closed.load());
    fflush(stdout);
    std::_Exit(0);   // the watchdog still sleeps
}
