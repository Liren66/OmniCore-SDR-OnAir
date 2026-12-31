// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The FY-3 receivers give the same result for the same samples, wherever malloc puts their buffers: Apple's FFT rounds in another order for a
// buffer that does not begin on 64 bytes. Every allocation of this program is moved by a chosen distance from such a place.
#include "dect2/fy3/fy3_gen.h"
#include "dect2/fy3/fy3_rx.h"

#include "../common/test_util.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <algorithm>
#include <vector>
using namespace dect2;

static size_t moved = 0;   // bytes: 0, 16, 32 or 48
#if defined(__GNUC__)
__attribute__((noinline))   // GCC warns about the pointer kept before the block when it sees through both
#endif
void* operator new(size_t n) {
    char* p = static_cast<char*>(std::malloc(n + 192));
    if (!p) throw std::bad_alloc();
    char* q = p + (64 - reinterpret_cast<uintptr_t>(p) % 64) + 64 + moved;
    reinterpret_cast<char**>(q)[-1] = p;
    return q;
}
#if defined(__GNUC__)
__attribute__((noinline))
#endif
void operator delete(void* q) noexcept { if (q) std::free(static_cast<char**>(q)[-1]); }
void operator delete(void* q, size_t) noexcept { operator delete(q); }

static Fy3Telemetry run(int product, double rate, const std::vector<cf32>& x, size_t off) {
    moved = off;
    Fy3Receiver rx(product);
    rx.configure(rate);
    for (size_t i = 0; i < x.size(); i += 65536) rx.feed(x.data() + i, std::min<size_t>(65536, x.size() - i));
    Fy3Telemetry t;
    rx.telemetry(t, 0);
    return t;
}

int main() {
    for (int k = 0; k < 10; k++) {
        const int product = k & 1;
        Fy3GenConfig g;
        g.product = product; g.rate = product ? 20e6 : 6e6; g.snrDb = 4.5 + k / 2; g.cfoHz = 7000.0 * (k - 4); g.clockPpm = 10.0 * (k - 5); g.seed = (uint32_t)(k + 1);
        std::vector<cf32> x((size_t)(g.rate * (product ? 0.3 : 0.55)));
        Fy3Generator gen(g);
        for (size_t i = 0; i < x.size(); i += 65536) gen.generate(x.data() + i, std::min<size_t>(65536, x.size() - i));
        const Fy3Telemetry a = run(product, g.rate, x, 0), b = run(product, g.rate, x, 16), c = run(product, g.rate, x, 48);
        for (const Fy3Telemetry* t : {&b, &c})
            CHECK(a.seq == t->seq && a.blocksOk == t->blocksOk && a.blocksBad == t->blocksBad && a.rsCorrected == t->rsCorrected && a.cfoHz == t->cfoHz && a.clockPpm == t->clockPpm
                  && a.snrDb == t->snrDb && a.constellation == t->constellation,
                  "input %d: %llu / %llu frames at %.9f Hz, moved %llu / %llu at %.9f Hz", k, (unsigned long long)a.blocksOk, (unsigned long long)a.blocksBad, a.cfoHz,
                  (unsigned long long)t->blocksOk, (unsigned long long)t->blocksBad, t->cfoHz);
        CHECK(a.seq > 0 && !a.constellation.empty(), "input %d: the receiver did not run", k);
    }
    return testSummary("fy3 repeat");
}
