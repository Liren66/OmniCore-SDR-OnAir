// DVB-S and DVB-S2 at rates where the receiver runs on several threads, as from a radio (nothing waits for a file): what comes out must not depend on how
// the samples are cut into blocks, on how evenly they come, or on the threads being held up by other programs.
// A fast carrier's decoder thread that stood still for a sixth of a second used to lose symbols without a word, and with them the lock (#994).
// DVBS_PACING_RUNS=200 for a long run, DVBS_PACING_FIRST=201 to go on from there.
#include "dect2/dvbs/dvbs_testkit.h"
#include "../../core/src/dvbs/dvbs_symthread.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <thread>

using namespace dect2;
using namespace dect2::dvbs;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

using clk = std::chrono::steady_clock;
static void sleepMs(double ms) { std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(ms)); }

struct Out { uint64_t good = 0, bad = 0, gaps = 0, first = 0, last = 0; };

struct Pace {
    unsigned seed = 0;            // 0: blocks of 65536 samples, no waiting
    bool live = false;            // at the speed of the radio
    bool blocking = false;        // as from a file
    uint64_t stallSamples = 0;    // the packet callback stands still at its first call until this many samples more came in, at most 1.5 s
};

// Packets after `end` are not counted: the last block of samples stays in the front end, and how long that one is differs
static Out run(const std::vector<cf32>& x, double fs, const Pace& pc, uint64_t end) {
    DvbsReceiver rx;
    rx.setComputeMode(0);
    rx.setBlocking(pc.blocking);
    rx.configure(fs);
    Out o;
    std::atomic<uint64_t> fed{0};
    std::mt19937 cbRng(pc.seed * 7 + 1), rng(pc.seed);
    bool stalled = false;
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        if (pc.stallSamples && !stalled) {
            stalled = true;
            const uint64_t until = fed.load() + pc.stallSamples;
            for (const auto t0 = clk::now(); fed.load() < until && clk::now() - t0 < std::chrono::milliseconds(1500);) sleepMs(2);
        }
        if (pc.seed && cbRng() % 16 == 0) sleepMs(cbRng() % 12);
        for (size_t i = 0; i < n; i++, p += 188) {
            const uint64_t ix = ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7];
            if (o.good && o.last >= end) return;
            uint8_t e[188];
            testPacket(ix, e);
            if ((p[1] & 0x80) || std::memcmp(p, e, 188)) { o.bad++; continue; }
            if (!o.good) o.first = ix; else if (ix != o.last + 1) o.gaps++;
            o.last = ix;
            o.good++;
        }
    });
    const auto t0 = clk::now();
    for (size_t i = 0; i < x.size();) {
        size_t m = 65536;
        if (pc.seed) m = rng() % 4 == 0 ? 1 + rng() % 6000 : 1 + rng() % 200000;
        m = std::min(m, x.size() - i);
        if (pc.live) std::this_thread::sleep_until(t0 + std::chrono::duration_cast<clk::duration>(std::chrono::duration<double>((double)i / fs)));
        if (pc.seed && rng() % 16 == 0) sleepMs(rng() % 15);
        rx.feed(x.data() + i, m);
        i += m;
        fed = i;
    }
    rx.flush();
    rx.setPacketCallback(nullptr);
    return o;
}

static std::vector<cf32> signal(int std_, int mod, int rate, double rs, double fs, double roll, double secs) {
    RunConfig rc = makeRun(std_, mod, rate, rs, fs, 20, secs);
    rc.sig.tx.rollOff = roll;
    DvbsSignalConfig c = rc.sig;
    uint64_t pn = 0;
    c.ts = [&pn](uint8_t* p) { testPacket(pn++, p); };
    DvbsSignal s(c);
    std::vector<cf32> x((size_t)(fs * secs));
    for (size_t i = 0; i < x.size(); i += 65536) s.generate(x.data() + i, std::min<size_t>(65536, x.size() - i));
    return x;
}

// The queue in front of a decoder thread: with a decoder that starts late every symbol still arrives, in order
static void queueKeepsAll() {
    SymbolThread th;
    uint64_t got = 0, wrong = 0;
    th.start([&](const cf32* z, size_t n) { if (!got) sleepMs(100); for (size_t i = 0; i < n; i++) if (z[i].real() != (float)(got++ & 0xFFFF)) wrong++; }, 1u << 16);
    std::vector<cf32> b(5000);
    for (uint64_t k = 0; k < 500000;) { for (cf32& v : b) v = cf32((float)(k++ & 0xFFFF), 0.f); th.push(b.data(), b.size()); }
    th.sync();
    CHECK(got == 500000 && wrong == 0, "queue: %llu of 500000 symbols, %llu out of order", (unsigned long long)got, (unsigned long long)wrong);
}

static void same(const char* what, int k, const Out& o, const Out& ref) {
    CHECK(o.bad == 0 && o.gaps == 0 && o.last == ref.last && o.first < ref.first + 3000 && o.good == o.last - o.first + 1,
          "%s run %d: %llu good (%llu..%llu), %llu bad, %llu gaps; steady feed %llu..%llu", what, k, (unsigned long long)o.good, (unsigned long long)o.first, (unsigned long long)o.last,
          (unsigned long long)o.bad, (unsigned long long)o.gaps, (unsigned long long)ref.first, (unsigned long long)ref.last);
}

int main() {
    const char* e = getenv("DVBS_PACING_RUNS");
    const int runs = e ? atoi(e) : 8;
    const char* f = getenv("DVBS_PACING_FIRST");
    const int first = f ? atoi(f) : 1;
    const double fs = 28e6, rs = 14e6;
    queueKeepsAll();
    {
        const std::vector<cf32> x = signal(1, kQpsk, 2, rs, fs, 0.35, 0.9);
        const uint64_t end = (uint64_t)(rs * 2 * 2 / 3 * 188 / 204 / 1504 * 0.87);
        const Out ref = run(x, fs, Pace{}, end);
        printf("DVB-S: %llu packets, %llu..%llu, %llu bad\n", (unsigned long long)ref.good, (unsigned long long)ref.first, (unsigned long long)ref.last, (unsigned long long)ref.bad);
        CHECK(ref.good > 1500 && ref.last == end && ref.bad == 0 && ref.gaps == 0, "DVB-S steady feed");
        Pace st; st.stallSamples = 10000000;      // five million symbols: 0.36 s
        same("DVB-S, decoder held up", 0, run(x, fs, st, end), ref);
        for (int k = first; k < first + runs; k++) { Pace p; p.seed = (unsigned)k; p.live = k % 4 == 0; same("DVB-S", k, run(x, fs, p, end), ref); }
    }
    {
        const std::vector<cf32> x = signal(2, k8psk, 6, rs, fs, 0.2, 0.5);
        const uint64_t end = (uint64_t)(rs * 1.98 / 1504 * 0.47);
        // the decoders of a live signal may skip frames on a slow computer, so only the long run is live here
        Pace p; p.blocking = e == nullptr; p.live = !p.blocking;
        const Out ref = run(x, fs, p, end);
        printf("DVB-S2: %llu packets, %llu..%llu, %llu bad\n", (unsigned long long)ref.good, (unsigned long long)ref.first, (unsigned long long)ref.last, (unsigned long long)ref.bad);
        CHECK(ref.good > 1500 && ref.last == end && ref.bad == 0 && ref.gaps == 0, "DVB-S2 steady feed");
        for (int k = first; k < first + runs; k++) { p.seed = (unsigned)k; same("DVB-S2", k, run(x, fs, p, end), ref); }
    }
    printf(fails ? "FAILED: %d\n" : "OK\n", fails);
    return fails ? 1 : 0;
}
