// A signal that goes away and comes back: the frames must come back with it, whatever the length of the gap and the noise in it. In the gap the symbol
// clock loop wandered off and the hunt tried other symbol rates, so the headers were found and the frames lost again, for up to seconds.
// Time is counted in samples. DVBS_RETURN_SEEDS=20 for a long run.
#include "dect2/dvbs/dvbs_gen.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// The part of the packets sent in the 2 s after the gap that was received
static double back(int standard, double gapSecs, unsigned seed) {
    const double fs = 2.4e6, rs = 1e6;
    dvbs::DvbsSignalConfig k;
    k.sampleRate = fs; k.snrDb = 200; k.seed = seed;
    k.tx.symbolRate = rs; k.tx.standard = standard; k.tx.rate = standard == 1 ? 2 : 8;    // 3/4, 5/6
    dvbs::DvbsSignal g(k);
    std::atomic<uint64_t> good{0};
    DvbsReceiver r;
    r.setBlocking(true);
    r.setPacketCallback([&](const uint8_t* p, size_t n, double) { for (size_t i = 0; i < n; i++) if (!(p[188 * i + 1] & 0x80)) good++; });
    r.configure(fs);
    r.setStandardHint(standard);
    r.setSymbolRate(rs);

    const size_t B = 24000;
    std::vector<cf32> b(B), pool((size_t)1 << 20);
    std::mt19937 rng(100 + seed);
    dect2::normal_distribution<float> nd(0, 1);
    for (auto& v : pool) v = cf32(nd(rng), nd(rng));
    std::vector<cf32> warm(200000 + seed * 7919u);      // the frames begin somewhere else with every seed
    g.generate(warm.data(), warm.size());
    double p = 0;
    for (size_t i = warm.size() - 100000; i < warm.size(); i++) p += std::norm(warm[i]) / 1e5;
    const float sigma = (float)std::sqrt(p * fs / rs / std::pow(10.0, 1.2) / 2);        // Es/N0 of 12 dB
    auto run = [&](double secs, bool on) {
        for (size_t left = (size_t)std::llround(secs * fs), n; left > 0; left -= n) {
            n = std::min(B, left);
            g.generate(b.data(), n);                    // the transmitter goes on in the gap
            const cf32* z = &pool[rng() % (pool.size() - B)];
            for (size_t j = 0; j < n; j++) b[j] = (on ? b[j] : cf32(0, 0)) + sigma * z[j];
            r.feed(b.data(), n);
        }
        r.flush();
    };
    run(0.5, false);
    run(2.5, true);
    CHECK(good.load() > 0, "standard %d seed %u: nothing received before the gap", standard, seed);
    run(gapSecs, false);
    const uint64_t before = good.load(), sent = g.packetsSent();
    run(2.0, true);
    return (double)(good.load() - before) / (double)(g.packetsSent() - sent);
}

int main() {
    const char* e = std::getenv("DVBS_RETURN_SEEDS");
    const unsigned seeds = e ? (unsigned)std::atoi(e) : 3;
    for (int standard : {2, 1})
        for (double gap : {0.3, 1.2, 3.0})
            for (unsigned s = 1; s <= seeds; s++) {
                const double part = back(standard, gap, s);
                printf("DVB-S%s gap %.1f s seed %u: %.0f %%\n", standard == 2 ? "2" : "", gap, s, 100 * part);
                CHECK(part >= 0.78, "standard %d gap %.1f s seed %u: only %.0f %% of the packets after it", standard, gap, s, 100 * part);
            }
    // The hunt looks at the signal every 0.16 s. When the return fell inside a look, the carrier loop stood still in about 1 start of 10 and no packets came
    // for 0.8 s. These starts did that; the steps of 2.5 ms around them are for the small differences between machines.
    struct Start { unsigned seed; double gap; };
    for (const Start& t : {Start{45, 0.5925}, Start{50, 0.6050}, Start{115, 0.6075}, Start{117, 0.6125}})
        for (int step = -1; step <= 1; step++) {
            const double gap = t.gap + 0.0025 * step, part = back(1, gap, t.seed);
            printf("DVB-S gap %.4f s seed %u: %.0f %%\n", gap, t.seed, 100 * part);
            CHECK(part >= 0.78, "standard 1 gap %.4f s seed %u: only %.0f %% of the packets after it", gap, t.seed, 100 * part);
        }
    printf(fails ? "%d FAILED\n" : "all good\n", fails);
    return fails ? 1 : 0;
}
