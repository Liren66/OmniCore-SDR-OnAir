// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the whole DVB-S2 receiver costs, all of its threads together, for a second of signal: a QPSK carrier with pilots at 2.6 Msym/s and an 8PSK
// carrier at 10 Msym/s, both 5 dB over their threshold. Measured against a chain of products that each wait for the one before, timed in the same
// program, so the processor does not matter. The packets must be right too: a receiver that loses frames is cheap.
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include "dect2/dvbs/dvbs_testkit.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
using namespace dect2;
using namespace dect2::dvbs;

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
constexpr bool kTimed = false;   // the checks of a sanitizer cost far more than the receiver
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
constexpr bool kTimed = false;
#else
constexpr bool kTimed = true;
#endif
#else
constexpr bool kTimed = true;
#endif

constexpr double kLeast = 0.4;   // s of processor time in each measurement
#ifdef __APPLE__
constexpr double kRoom = 1;
#else
constexpr double kRoom = 3;      // other processors and compilers need more of the same chain
#endif

struct Carrier {
    const char* name;
    int mod, rate;
    bool pilots;
    double symbolRate, sampleRate;
    double secs;                 // of signal behind the first kLock seconds
    double most;                 // million products for a second of signal
};
constexpr double kLock = 0.6;    // s: the search and the first frames are not timed
// The limits are twice what an Apple processor measured: 145 and 386 (590 while other programs ran). The receiver before its phase refinement, carrier
// loop, impulse handling and demapper were made faster took 210 and 725 (1100): the limits let it through on a quiet computer. They catch a receiver
// that becomes dearer than that.
static const Carrier kCarriers[] = {
    {"QPSK 1/2, pilots, 2.6 Msym/s", kQpsk, 4, true, 2.6e6, 6e6, 5, 290},
    {"8PSK 2/3, 10 Msym/s", k8psk, 5, false, 10e6, 20e6, 1.5, 770},
};

static double product() {        // seconds for one
    volatile float seed = 1.0000001f;
    const float m = seed;
    float v = 1;
    double n = 0, t = 0;
    const double t0 = threadCpuSecs();
    while (t < kLeast) {
        for (int k = 0; k < 1000000; k++) v = v * m + 1e-9f;
        if (v > 1e6f) v = 1;
        n += 1e6;
        t = threadCpuSecs() - t0;
    }
    seed = v;
    return t / n;
}

int main() {
    for (const Carrier& c : kCarriers) {
        constexpr size_t B = 65536;
        DvbsSignalConfig s;
        s.tx.standard = 2; s.tx.mod = c.mod; s.tx.rate = c.rate; s.tx.pilots = c.pilots; s.tx.rollOff = 0.25; s.tx.symbolRate = c.symbolRate;
        s.sampleRate = c.sampleRate; s.snrDb = s2QefEsN0(c.mod, c.rate, false) + 5; s.cfoHz = 20e3; s.clockPpm = 5;
        uint64_t sent = 0;
        s.ts = [&](uint8_t* p) { testPacket(sent++, p); };
        DvbsSignal sig(s);
        const size_t lock = (size_t)(kLock * c.sampleRate) / B, blocks = lock + (size_t)(c.secs * c.sampleRate) / B;
        std::vector<cf32> x(B);
        std::vector<int8_t> q(blocks * B * 2);   // as a radio gives it
        uint64_t sentLock = 0;
        for (size_t b = 0; b < blocks; b++) {
            if (b == lock) sentLock = sent;
            sig.generate(x.data(), B);
            for (size_t i = 0; i < B; i++) {
                q[2 * (b * B + i)] = (int8_t)std::lround(std::clamp(x[i].real() * 127.f, -127.f, 127.f));
                q[2 * (b * B + i) + 1] = (int8_t)std::lround(std::clamp(x[i].imag() * 127.f, -127.f, 127.f));
            }
        }
        const double secs = (double)((blocks - lock) * B) / c.sampleRate;
        double best = 1e9, spent = 1e9;
        for (int k = 0; k < 5; k++) {            // the best of five: other programs run too
            uint64_t good = 0, bad = 0, lost = 0, first = 0, next = 0;
            DvbsReceiver rx;
            rx.setBlocking(true); rx.setComputeMode(0);
            rx.configure(c.sampleRate); rx.setSymbolRate(c.symbolRate); rx.setStandardHint(2); rx.setRollOff(0.25);
            rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
                for (size_t i = 0; i < n; i++, p += 188) {
                    const uint64_t at = ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7];
                    uint8_t want[188];
                    testPacket(at, want);
                    if (std::memcmp(p, want, 188) != 0) { bad++; continue; }
                    if (!good) first = at;
                    else if (at != next) lost++;
                    good++; next = at + 1;
                }
            });
            const auto feed = [&](size_t from, size_t to) {
                for (size_t b = from; b < to; b++) {
                    for (size_t i = 0; i < B; i++) x[i] = cf32((float)q[2 * (b * B + i)], (float)q[2 * (b * B + i) + 1]) * (1.f / 127.f);
                    rx.feed(x.data(), B);
                }
                rx.flush();
            };
            const double one = product();
            feed(0, lock);
            const double t0 = processCpuSecs();
            feed(lock, blocks);
            const double t = processCpuSecs() - t0;
            best = std::min(best, t / secs / one * 1e-6);
            spent = std::min(spent, t);
            // every packet of the timed stretch, but for the last frames: the generator is ahead of its samples, and the receiver waits for a frame's end
            const uint64_t frame = (uint64_t)s2Dims(c.mod, c.rate, false).kbch / 1504 + 1;
            if (k == 0) printf("%s: packets %llu to %llu, timed from %llu, sent %llu\n", c.name, (unsigned long long)first, (unsigned long long)next, (unsigned long long)sentLock, (unsigned long long)sent);
            CHECK(good && bad == 0 && lost == 0, "%s: %llu packets, %llu wrong, %llu gaps", c.name, (unsigned long long)good, (unsigned long long)bad, (unsigned long long)lost);
            CHECK(first <= sentLock && next + 4 * frame >= sent, "%s: packets %llu to %llu, timed from %llu, sent %llu", c.name, (unsigned long long)first, (unsigned long long)next, (unsigned long long)sentLock, (unsigned long long)sent);
        }
        printf("%s: %.0f million products a second of signal (limit %.0f), %.2f s of processor time each\n", c.name, best, c.most * kRoom, spent);
        CHECK(spent > kLeast, "%s: only %.2f s of processor time", c.name, spent);
        CHECK(!kTimed || best < c.most * kRoom, "%s: %.0f million products a second of signal", c.name, best);
    }
    return testSummary("dvbs_s2cost");
}
