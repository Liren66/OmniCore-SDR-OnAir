// The start of a narrow DVB-S2 carrier, sent as it is or with a mirrored spectrum, steady or drifting by 1 kHz a second, in several patterns of noise.
// By the time there are enough symbols for the search the drift has moved the carrier 2 % of the symbol rate and more from where it was found, and
// there a header alone fits both senses of the spectrum equally well. Every start must take the right one, at the first try. And the search itself,
// on symbols alone: the sense for each frequency, and nothing in noise. Simulated signals only.
#include "dect2/dvbs/dvbs_testkit.h"
#include "dect2/dvbs/dvbs_s2.h"
#include "dect2/common/stable_random.h"
#include "../../core/src/dvbs/dvbs_s2hunt.h"
#include "../../core/src/dvbs/dvbs_spec.h"
#include "../common/jobs.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace dect2;
using namespace dect2::dvbs;
using testjobs::jprintf;

static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: "); jprintf(__VA_ARGS__); jprintf("\n"); fails++; } } while (0)

static constexpr double kPi = 3.14159265358979323846;

// 50 ksym/s, QPSK 1/2, Es/N0 10 dB, 100 kHz from the centre: from the radio's samples to the packets
static void start(bool mirrored, double drift, unsigned seed) {
    const double fs = 2e6, rs = 50e3, at = 100e3, secs = 7;
    RunConfig rc = makeRun(2, kQpsk, 3, rs, fs, 200, secs);
    rc.sig.tx.rollOff = 0.20; rc.sig.seed = seed; rc.sig.cfoHz = mirrored ? -at : at;
    uint64_t pn = 0;
    rc.sig.ts = [&](uint8_t* t) { testPacket(pn++, t); };
    const double bitrate = dvbsNetBitrate(rc.sig.tx);
    DvbsSignal sg(rc.sig);
    std::vector<cf32> x((size_t)(fs * secs));
    for (size_t i = 0; i < x.size(); i += 65536) sg.generate(&x[i], std::min<size_t>(65536, x.size() - i));
    double P = 0;
    for (size_t i = x.size() / 2; i < x.size() / 2 + 100000; i++) P += std::norm(x[i]);
    const float g = (float)std::sqrt(10.0 * rs / fs / (P / 1e5));
    std::mt19937_64 rng(seed * 100 + 7);
    dect2::normal_distribution<float> nd(0.f, std::sqrt(0.5f));
    for (size_t i = 0; i < x.size(); i++) {
        const double t = (double)i / fs, turns = 0.5 * drift * t * t, a = 2 * kPi * (turns - std::floor(turns));
        const float re = nd(rng), im = nd(rng);
        x[i] = 0.05f * (g * (mirrored ? std::conj(x[i]) : x[i]) * cf32((float)std::cos(a), (float)std::sin(a)) + cf32(re, im));
    }
    DvbsReceiver rx;
    rx.setBlocking(true);
    rx.setComputeMode(0);
    rx.configure(fs);
    rx.selectCarrier(true, at);
    int locks = 0, wrong = 0, lost = 0;
    double first = -1;                      // when the first packet received was sent
    uint64_t bad = 0;
    rx.setLogCallback([&](const std::string& m) {
        if (m.find("QPSK 1/2") != std::string::npos) { locks++; wrong += (m.find("inverted") != std::string::npos) != mirrored; }
        lost += m.find("synchronisation lost") != std::string::npos;
    });
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        for (size_t i = 0; i < n; i++, p += 188) {
            const uint64_t ix = ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7];
            uint8_t e[188];
            testPacket(ix, e);
            if (std::memcmp(p, e, 188)) { bad++; continue; }
            if (first < 0) first = (double)ix * 1504 / bitrate;
        }
    });
    for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
    rx.flush();
    const char* what = mirrored ? "mirrored" : "plain";
    jprintf("%s, drift %.0f Hz/s, noise %u: first packet %.2f s, %d locks, %d lost\n", what, drift, seed, first, locks, lost);
    CHECK(first >= 0 && first < 3, "%s, drift %.0f Hz/s, noise %u: the first packet is from %.2f s", what, drift, seed, first);
    CHECK(locks == 1 && !wrong && !lost && !bad, "%s, drift %.0f Hz/s, noise %u: %d locks, %d of the wrong sense, %d lost, %d bad packets", what, drift, seed,
          locks, wrong, lost, (int)bad);
}

// Symbols of a DVB-S2 carrier (QPSK 1/2, no pilots; random data) `off` radians per symbol away, or noise alone
static std::vector<cf32> symbols(double off, bool mirrored, bool noiseOnly, unsigned seed) {
    const int L = s2PlsFrameSymbols(s2PlsValue(4, false, false));
    cf32 hdr[90];
    s2PlHeader(4, false, false, hdr);
    std::mt19937_64 rng(seed);
    dect2::normal_distribution<float> nd(0.f, std::sqrt(0.05f));
    std::vector<cf32> z(100000);
    for (size_t i = 0; i < z.size(); i++) {
        const int k = (int)((i + (size_t)L - 5000) % (size_t)L);
        const uint64_t r = rng();
        const cf32 s = noiseOnly ? cf32(0, 0) : k < 90 ? hdr[k] : cf32(r & 1 ? 0.70710678f : -0.70710678f, r & 2 ? 0.70710678f : -0.70710678f);
        const double a = std::remainder(off * (double)i, 2 * kPi);
        const cf32 y = s * cf32((float)std::cos(a), (float)std::sin(a));
        const float re = nd(rng), im = nd(rng);
        z[i] = (mirrored ? std::conj(y) : y) + cf32(re, im);
    }
    return z;
}

int main() {
    testjobs::Jobs jobs;
    for (unsigned seed : {2u, 5u, 6u, 8u, 23u, 26u})
        for (bool mirrored : {false, true}) jobs.add([=] { start(mirrored, 1000, seed); });
    for (unsigned seed : {1u, 2u, 3u})
        for (bool mirrored : {false, true}) jobs.add([=] { start(mirrored, 0, seed); });
    for (int k = -6; k <= 6; k++) for (bool mirrored : {false, true}) jobs.add([=] {
        const double off = 0.1 * k;
        const std::vector<cf32> z = symbols(off, mirrored, false, 40 + (unsigned)(k + 6));
        const S2HuntResult h = s2Hunt(z.data(), z.size(), false, false);
        CHECK(h.ok && h.modcod == 4 && !h.shortFrame && !h.pilots && h.firstPos == 5000 && h.headers == 3, "symbols, %+.1f rad, mirrored %d: found %d, MODCOD %d at %d, %d headers",
              off, mirrored, h.ok, h.modcod, (int)h.firstPos, h.headers);
        CHECK(h.inverted == mirrored && std::fabs(h.phi - off) < 0.01, "symbols, %+.1f rad, mirrored %d: taken as %d at %+.3f rad", off, mirrored, h.inverted, h.phi);
    });
    // A little beyond the frequencies that are searched first: the slope of the header there must not pass for another one
    for (int k = 0; k < 48; k++) jobs.add([=] {
        const bool mirrored = k & 1;
        const double off = (k & 2 ? -1 : 1) * (0.17 + 0.01 * (k / 4));
        const std::vector<cf32> z = symbols(off, mirrored, false, 200 + (unsigned)k);
        const S2HuntResult h = s2Hunt(z.data(), z.size(), false, false);
        CHECK(h.ok && h.modcod == 4 && h.firstPos == 5000 && h.inverted == mirrored && std::fabs(h.phi - off) < 0.01,
              "symbols, %+.2f rad, mirrored %d: found %d, MODCOD %d at %d, taken as %d at %+.3f rad", off, mirrored, h.ok, h.modcod, (int)h.firstPos, h.inverted, h.phi);
    });
    // A drift of 0.08 rad per symbol in a frame: the three headers do not follow from each other, and the first is where to start
    for (bool mirrored : {false, true}) for (unsigned seed = 0; seed < 4; seed++) jobs.add([=] {
        std::vector<cf32> z = symbols(0, mirrored, false, 60 + seed);
        for (size_t i = 0; i < z.size(); i++) {
            const double t = (double)i, a = std::remainder(0.5 * 0.08 / 32490 * t * t + 0.15 * t, 2 * kPi);
            z[i] *= cf32((float)std::cos(a), (float)std::sin(a));
        }
        const S2HuntResult h = s2Hunt(z.data(), z.size(), false, false);
        CHECK(h.ok && h.modcod == 4 && h.firstPos == 5000 && h.inverted == mirrored, "drifting symbols, noise %u, mirrored %d: found %d, MODCOD %d at %d, taken as %d",
              seed, mirrored, h.ok, h.modcod, (int)h.firstPos, h.inverted);
    });
    // The searches of noise alone: a weak chain may turn up now and then as it always could, but never a clear header
    for (unsigned seed = 0; seed < 12; seed++) jobs.add([=] {
        const std::vector<cf32> z = symbols(0, false, true, 80 + seed);
        const S2HuntResult h = s2Hunt(z.data(), z.size(), false, false);
        CHECK(!h.ok || h.snrDb < 3, "a clear header in noise %u: MODCOD %d, %d headers, %.1f dB", seed, h.modcod, h.headers, h.snrDb);
    });
    jobs.run();
    if (!fails) jprintf("ok\n");
    return fails ? 1 : 0;
}
