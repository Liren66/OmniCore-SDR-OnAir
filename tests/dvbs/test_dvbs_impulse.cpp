// DVB-S and DVB-S2 under impulse noise: 20 us of strong noise every 10 ms (switches, motors, radars). An impulse takes a few dozen symbols out of a frame,
// which the error correction makes good. It must not turn the signal down for milliseconds, hide the carrier from the search or spoil the frame around it.
#include "dect2/dvbs/dvbs_testkit.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2;
using namespace dect2::dvbs;

static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { g_fail++; std::printf("FAIL %s:%d ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct Run { int standard; double rs, fs, lead, secs; bool pilots; };

// Good packets, as a part of those sent, in `secs` of signal after `lead` seconds of noise. impulseDb: over the signal's mean power (0: no impulses)
static double received(const Run& r, double impulseDb, uint32_t seed, size_t block) {
    DvbsSignalConfig s;
    s.tx.standard = r.standard; s.tx.mod = kQpsk; s.tx.rate = r.standard == 1 ? 1 : 5; s.tx.pilots = r.pilots; s.tx.rollOff = r.standard == 1 ? 0.35 : 0.2;
    s.tx.symbolRate = r.rs; s.sampleRate = r.fs; s.seed = seed; s.snrDb = 12;
    uint64_t sent = 0;
    s.ts = [&](uint8_t* p) { testPacket(sent++, p); };
    DvbsSignal sig(s);
    const size_t nl = (size_t)(r.lead * r.fs), ns = (size_t)(r.secs * r.fs);
    std::vector<cf32> x(nl + ns);
    sig.generate(x.data() + nl, ns);
    double p = 0;
    for (size_t i = nl; i < x.size(); i++) p += std::norm(x[i]);
    p /= (double)ns;
    const double ps = p / (1 + r.fs / r.rs / std::pow(10.0, 1.2));
    genutil::NoiseSource nz(seed);
    nz.add(x.data(), nl, (float)std::sqrt((p - ps) / 2));
    if (impulseDb > 0) {
        const size_t len = (size_t)(20e-6 * r.fs), period = (size_t)(10e-3 * r.fs);
        for (size_t a = period / 3; a + len < x.size(); a += period + (a * 7919) % (period / 20)) nz.add(x.data() + a, len, (float)std::sqrt(ps * std::pow(10.0, impulseDb / 10) / 2));
    }
    DvbsReceiver rx;
    rx.setBlocking(true); rx.configure(r.fs); rx.setStandardHint(r.standard); rx.setSymbolRate(r.rs);
    uint64_t good = 0;
    rx.setPacketCallback([&](const uint8_t* q, size_t n, double) { for (size_t i = 0; i < n; i++) good += (q[i * 188 + 1] & 0x80) ? 0 : 1; });
    for (size_t i = 0; i < x.size(); i += block) rx.feed(x.data() + i, std::min(block, x.size() - i));
    rx.flush();
    return (double)good / (double)std::max<uint64_t>(1, sent);
}

int main() {
    const Run slow = {2, 2586148.0, 6e6, 0.5, 1.2, true}, fast = {2, 11e6, 25e6, 0.1, 0.4, false}, s1 = {1, 2.5e6, 6e6, 0.3, 0.8, false};
    for (double db : {40.0, 20.0}) {
        double sum = 0;
        for (uint32_t seed = 1; seed <= 4; seed++) sum += received(slow, db, seed, 8192) / 4;
        std::printf("DVB-S2 2.6 Msym/s, impulses %+.0f dB: %.3f\n", db, sum);
        CHECK(sum > 0.5, "2.6 Msym/s %+.0f dB: %.3f", db, sum);
    }
    // the start is a larger part of these short runs: against the same signal without impulses
    for (const Run& r : {fast, s1}) {
        const double clean = received(r, 0, 1, 8192), hit = received(r, 40, 1, 8192);
        std::printf("%s %.1f Msym/s: %.3f without impulses, %.3f with\n", r.standard == 1 ? "DVB-S" : "DVB-S2", r.rs / 1e6, clean, hit);
        CHECK(clean > 0.3 && hit > 0.7 * clean, "%.1f Msym/s: %.3f without impulses, %.3f with", r.rs / 1e6, clean, hit);
    }
    const double a = received(slow, 40, 1, 8192), b = received(slow, 40, 1, 1000);
    CHECK(a == b, "blocks of 8192: %.4f, of 1000: %.4f", a, b);
    std::printf(g_fail ? "%d FAILED\n" : "all passed\n", g_fail);
    return g_fail ? 1 : 0;
}
