// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a locked DVB-C receiver asks of the memory, counted at operator new: it must not keep more and more of it (annex B used to store
// bits that nothing read, some 50 MB every second). Simulated signals.
#include "dect2/dvbc/dvbc_rx.h"
#include "dect2/dvbc/dvbc.h"
#include "dect2/dvbc/j83b.h"
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <vector>
using namespace dect2;
static std::atomic<long long> live{0};
// a header of 16 bytes in front of every block holds its size
__attribute__((noinline)) void* operator new(size_t n) { void* p = std::malloc(n + 16); if (!p) throw std::bad_alloc(); std::memcpy(p, &n, sizeof n); live += (long long)n; return (char*)p + 16; }
__attribute__((noinline)) void operator delete(void* p) noexcept { if (!p) return; void* b = (char*)p - 16; size_t n; std::memcpy(&n, b, sizeof n); live -= (long long)n; std::free(b); }
void operator delete(void* p, size_t) noexcept { operator delete(p); }
void* operator new[](size_t n) { return operator new(n); }
void operator delete[](void* p) noexcept { operator delete(p); }
void operator delete[](void* p, size_t) noexcept { operator delete(p); }
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    struct C { const char* name; int qam; bool b; };
    for (const C c : {C{"annex A 256-QAM", 4, false}, C{"annex B 64-QAM", 2, true}, C{"annex B 256-QAM", 4, true}}) {
        const double fs = 10e6;
        dvbc::SignalConfig sc; sc.qam = c.qam; sc.sampleRate = fs; sc.snrDb = 36;
        auto n = std::make_shared<uint64_t>(0);
        auto packet = [n](uint8_t* p) { uint32_t x = (uint32_t)(*n + 1) * 2654435761u; for (int k = 4; k < 188; k++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; p[k] = (uint8_t)(x >> 24); } p[100] = p[150] = 0x5A; p[0] = 0x47; p[1] = 1; p[2] = 0; p[3] = (uint8_t)(0x10 | ((*n)++ & 15)); };
        sc.ts = packet;
        if (c.b) {
            j83b::EncConfig ec; ec.qam256 = c.qam == 4; ec.control = 0;
            auto enc = std::make_shared<j83b::J83bEncoder>(ec);
            sc.symbolRate = c.qam == 4 ? j83b::kSymRate256 : j83b::kSymRate64; sc.rollOff = c.qam == 4 ? j83b::kRollOff256 : j83b::kRollOff64;
            sc.symbols = [enc, packet](std::vector<cf32>& out) { const size_t was = out.size(); for (int i = 0; i < 2000 && out.size() == was; i++) { uint8_t p[188]; packet(p); enc->push(p); enc->take(out); } };
        }
        dvbc::Signal sig(sc);
        DvbcReceiver rx; rx.configure(fs); rx.setBlocking(true); rx.setSymbolRate(sc.symbolRate); rx.setQam(c.qam); rx.setAnnexB(c.b);
        std::atomic<size_t> good{0};
        rx.setPacketCallback([&](const uint8_t* p, size_t k, double) { for (size_t i = 0; i < k; i++) good += p[i * 188 + 100] == 0x5A && p[i * 188 + 150] == 0x5A; });
        std::vector<cf32> buf(65536);
        const auto run = [&](double secs) { for (size_t i = 0; i < (size_t)(secs * fs / (double)buf.size()); i++) { sig.generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); rx.flush(); } };
        run(2.5);   // lock, and the buffers grow to their size
        const long long was = live; const size_t before = good;
        const double secs = 2; run(secs);
        const double grown = (double)(live - was) / secs;
        const double rate = (double)(good - before) / secs;
        printf("%s: %.0f packets/s, memory kept %+.0f kB per second\n", c.name, rate, grown / 1e3);
        CHECK(rate > 10000, "%s: only %.0f packets a second", c.name, rate);
        CHECK(grown < 200e3, "%s: the receiver keeps %.0f kB more every second", c.name, grown / 1e3);
    }
    printf(fails ? "dvbc work FAILED\n" : "dvbc work passed\n");
    return fails ? 1 : 0;
}
