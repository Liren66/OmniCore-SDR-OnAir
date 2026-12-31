// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-C2: the search without a signal and the ways in and out of a lock. No lock in white and in narrow noise, a signal that starts within
// noise loses nothing of its first frame, one that fades is found again at its new timing, a reset, another frequency and another signal
// offset leave nothing of the old reception behind, the size of the input blocks does not matter, broken samples do no harm.
// Every time here is taken from the number a packet carries, so the speed of the machine does not matter.
#include "dect2/dvbc2/dvbc2_gen.h"
#include "dect2/dvbc2/dvbc2_rx.h"
#include "../common/cpu_time.h"   // windows.h for TerminateProcess
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::dvbc2;

static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

constexpr double kRate = 10e6;
constexpr double kPi2 = 6.283185307179586;

// packet n of stream `tag`: the tag in the PID, the number in bytes 4..7
static void testPacket(int tag, uint32_t n, uint8_t* p) {
    uint32_t st = (n * 2654435761u) ^ (0x9e3779b9u + (uint32_t)tag);
    p[0] = 0x47; p[1] = 1; p[2] = (uint8_t)tag; p[3] = (uint8_t)(0x10 | (n & 15));
    for (int i = 0; i < 4; i++) p[4 + i] = (uint8_t)(n >> (24 - 8 * i));
    for (int i = 8; i < 188; i++) { st = st * 1664525u + 1013904223u; p[i] = (uint8_t)(st >> 24); }
}

struct Signal {
    std::vector<cf32> x;
    double packetRate = 0;    // per second of the signal: packet n goes out n / packetRate after the start, a FEC block later at most
};
constexpr double kTune = 155038;   // the nominal centre as an absolute carrier (346 MHz); the system sits on the next multiple of its pilot spacing

// 16-QAM 4/5 in a narrow slice (cheap to decode), noise 20 dB below
static Signal makeSignal(int tag, double secs, double rate = kRate, double cfo = 3000, double ppm = 8) {
    GenConfig c = defaultSystem(1, (int64_t)kTune);
    SliceConfig& s = c.slices[0];
    s.offsetLeft = -40; s.offsetRight = 40;
    s.plps[0].mod = 1; s.plps[0].cod = 3; s.plps[0].fecType = 0;
    auto n = std::make_shared<uint32_t>(0);
    s.plps[0].ts = [tag, n](uint8_t* p) { testPacket(tag, (*n)++, p); };
    c.sampleRate = rate; c.cfoHz = cfo; c.clockPpm = ppm; c.snrDb = 20; c.seed = (unsigned)tag;
    Generator g(c);
    Signal r;
    r.x.resize((size_t)(secs * rate));
    g.generate(r.x.data(), r.x.size());
    r.packetRate = g.netBitrate(0, 0) / (188 * 8);
    return r;
}

static std::vector<cf32> white(size_t n, unsigned seed, float rms = 0.2f) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, rms * 0.70710678f);
    std::vector<cf32> x(n);
    for (auto& v : x) { const float a = nd(rng), b = nd(rng); v = cf32(a, b); }
    return x;
}
// noise of `width` Hz beside the centre (one pole), over a weak white floor
static std::vector<cf32> coloured(size_t n, unsigned seed, double width, double rate) {
    std::vector<cf32> x = white(n, seed);
    const float k = (float)std::exp(-kPi2 / 2 * width / rate), g = std::sqrt(1 - k * k);
    const cf32 step((float)std::cos(kPi2 * 0.25 * width / rate), (float)std::sin(kPi2 * 0.25 * width / rate));
    cf32 s(0, 0);
    for (auto& v : x) { s = s * step * k + g * v; v = s + 0.01f * v; }
    return x;
}
static void shift(std::vector<cf32>& x, double hz) {
    for (size_t i = 0; i < x.size(); i++) { const double a = kPi2 * std::fmod(hz / kRate * (double)i, 1.0); x[i] *= cf32((float)std::cos(a), (float)std::sin(a)); }
}
static void append(std::vector<cf32>& a, const std::vector<cf32>& b) { a.insert(a.end(), b.begin(), b.end()); }

struct Rx {
    Dvbc2Receiver rx;
    std::vector<uint8_t> out;
    std::atomic<int> locks{0};         // times a symbol timing was found
    Rx(double rate = kRate, double offset = 0, double tune = kTune) {
        rx.setLogCallback([this](const std::string& m) { locks += m.find("symbol timing found") != std::string::npos; });
        rx.setPacketCallback([this](const uint8_t* p, size_t n, double) { out.insert(out.end(), p, p + 188 * n); });
        rx.setBlocking(true);
        rx.setCenterHz(tune * kCarrierSpacingHz);
        rx.setSignalOffset(offset);
        rx.configure(rate);
    }
    void feed(const std::vector<cf32>& x, size_t block = 65536) { for (size_t i = 0; i < x.size(); i += block) rx.feed(x.data() + i, std::min(block, x.size() - i)); }
    Dvbc2Telemetry now() { rx.flush(); Dvbc2Telemetry t; rx.telemetry(t, 0); return t; }
    // the numbers of the intact packets of a stream, in the order they came
    std::vector<uint32_t> numbers(int tag) const {
        std::vector<uint32_t> r;
        uint8_t w[188];
        for (size_t i = 0; i + 188 <= out.size(); i += 188) {
            const uint8_t* p = &out[i];
            if (p[1] != 1 || p[2] != tag) continue;
            const uint32_t n = (uint32_t)p[4] << 24 | (uint32_t)p[5] << 16 | (uint32_t)p[6] << 8 | p[7];
            testPacket(tag, n, w);
            if (memcmp(w, p, 188) == 0) r.push_back(n);
        }
        return r;
    }
};

// ---------------------------------------------------------------- 1024- and 4096-QAM as the first thing a program receives
// (the error correction's codes are made once and kept: what comes first makes them)
static void testLargeFirst() {
    struct { int mod, cod; double snr; } cases[] = {{4, 2, 33}, {5, 3, 40}};
    for (auto& k : cases) {
        GenConfig c = defaultSystem(1, (int64_t)kTune);
        SliceConfig& s = c.slices[0];
        s.offsetLeft = -40; s.offsetRight = 40;
        s.plps[0].mod = k.mod; s.plps[0].cod = k.cod; s.plps[0].fecType = 1;
        auto n = std::make_shared<uint32_t>(0);
        s.plps[0].ts = [n](uint8_t* p) { testPacket(3, (*n)++, p); };
        c.sampleRate = kSampleRate; c.snrDb = k.snr;
        std::vector<cf32> x((size_t)(0.1 * kSampleRate));
        Generator(c).generate(x.data(), x.size());
        Rx r(kSampleRate);
        r.feed(x);
        const Dvbc2Telemetry t = r.now();
        const size_t good = r.numbers(3).size();
        printf("modulation %d, code %d first: %zu packets, %llu blocks bad\n", k.mod, k.cod, good, (unsigned long long)t.blocksBad);
        CHECK(good > 100 && t.blocksOk > 4 * t.blocksBad, "modulation %d, code %d first: %zu packets, %llu blocks good, %llu bad", k.mod, k.cod, good,
              (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    }
}

// ---------------------------------------------------------------- noise
// 25 s each, 1.1 s of samples repeated: the looks never fall on the same place twice
static void testNoise() {
    struct { const char* name; double width; } kinds[] = {{"white", 0}, {"300 kHz", 300e3}, {"3 MHz", 3e6}};
    for (auto& k : kinds) {
        Rx r(kSampleRate);
        const std::vector<cf32> x = k.width > 0 ? coloured(10000019, 5, k.width, kSampleRate) : white(10000019, 6);
        for (int i = 0; i < 23; i++) r.feed(x, 1 << 18);
        const Dvbc2Telemetry t = r.now();
        printf("%s noise: %d locks\n", k.name, r.locks.load());
        CHECK(r.locks == 0 && t.state == 0 && r.out.empty(), "%s noise: %d locks, state %d, %zu bytes", k.name, r.locks.load(), t.state, r.out.size());
    }
}

// ---------------------------------------------------------------- a signal that starts after 1 s of noise
static void testStart() {
    const Signal s = makeSignal(1, 0.08);
    const std::vector<cf32> noise = white((size_t)(1.03 * kRate), 9, 0.03f);
    const int look = 34 * 291200, window = 77350;   // the 35th look (one every 64 symbols) and its length (17 symbols)
    const int starts[] = {look, look + 40000, look + window - 4000, look + window + 2000, look + 180000, look + 285000};
    for (int k = 0; k < 6; k++) {
        std::vector<cf32> x(noise.begin(), noise.begin() + starts[k]);
        append(x, s.x);
        Rx r;
        r.feed(x);
        r.rx.flush();
        const std::vector<uint32_t> n = r.numbers(1);
        const double first = n.empty() ? 1e9 : 1e3 * n.front() / s.packetRate, last = n.empty() ? 0 : 1e3 * n.back() / s.packetRate;
        printf("start after %.0f ms: %zu packets, %.1f .. %.1f ms\n", 1e3 * starts[k] / kRate, n.size(), first, last);
        CHECK(first < 1, "start %d: the first packet is from %.1f ms after the start", k, first);
        CHECK(last > 60, "start %d: the last packet is from %.1f ms", k, last);
        CHECK(!n.empty() && n.size() == n.back() - n.front() + 1, "start %d: %zu packets, not all", k, n.size());
    }
}

// ---------------------------------------------------------------- a carrier that drifts, on the air at once and after noise
static void testDrift(const Signal& s) {
    const size_t length = (size_t)(0.25 * kRate);
    for (double drift : {35e3, 60e3, -60e3}) for (size_t start : {(size_t)0, (size_t)(0.12 * kRate)}) {
        std::vector<cf32> x = white(start, 9, 0.03f);
        for (size_t i = 0; i < length; i++) {
            const double t = (double)i / kRate, a = kPi2 * std::fmod(0.5 * drift * t * t, 1.0);
            x.push_back(s.x[i] * cf32((float)std::cos(a), (float)std::sin(a)));
        }
        Rx r;
        r.feed(x);
        const Dvbc2Telemetry t = r.now();
        const std::vector<uint32_t> n = r.numbers(1);
        const double first = n.empty() ? 1e9 : 1e3 * n.front() / s.packetRate, last = n.empty() ? 0 : 1e3 * n.back() / s.packetRate;
        printf("drift of %.0f kHz/s, start after %.0f ms: %zu packets, %.1f .. %.1f ms, %.0f Hz\n", drift / 1e3, 1e3 * (double)start / kRate, n.size(), first, last, t.cfoHz);
        CHECK(t.state == 4 && t.syncLosses == 0, "drift %.0f start %zu: state %d, %llu losses", drift, start, t.state, (unsigned long long)t.syncLosses);
        CHECK(first < 1 && last > 230 && n.size() == n.back() - n.front() + 1, "drift %.0f start %zu: %zu packets, %.1f .. %.1f ms", drift, start, n.size(), first, last);
    }
}

// a recording that starts within a frame: the carrier drifts for up to 200 ms before the first preamble
static void testDriftWaiting() {
    const Signal s = makeSignal(1, 0.65, kSampleRate, 0, 0);
    const double frame = 1e3 * (kDataSymbols + 1) * symbolSeconds(1);
    struct { double drift, start; } cases[] = {{8e3, 26}, {20e3, 128}, {-10e3, 51}, {60e3, 102}, {-60e3, 26}};   // Hz/s, ms
    for (auto& c : cases) {
        std::vector<cf32> x(s.x.begin() + (ptrdiff_t)(1e-3 * c.start * kSampleRate), s.x.end());
        for (size_t i = 0; i < x.size(); i++) {
            const double t = (double)i / kSampleRate, a = kPi2 * std::fmod(0.5 * c.drift * t * t, 1.0);
            x[i] *= cf32((float)std::cos(a), (float)std::sin(a));
        }
        Rx r(kSampleRate);
        r.feed(x);
        const Dvbc2Telemetry t = r.now();
        const std::vector<uint32_t> n = r.numbers(1);
        const double first = n.empty() ? 1e9 : 1e3 * n.front() / s.packetRate, last = n.empty() ? 0 : 1e3 * n.back() / s.packetRate;
        printf("drift of %.0f kHz/s from %.0f ms on: %d locks, %zu packets, %.1f .. %.1f ms\n", c.drift / 1e3, c.start, r.locks.load(), n.size(), first, last);
        CHECK(r.locks == 1 && t.state == 4 && t.syncLosses == 0, "drift %.0f from %.0f ms: %d locks, state %d, %llu losses", c.drift, c.start, r.locks.load(), t.state, (unsigned long long)t.syncLosses);
        CHECK(first < frame + 2 && last > 630 && n.size() == n.back() - n.front() + 1, "drift %.0f from %.0f ms: %zu packets, %.1f .. %.1f ms", c.drift, c.start, n.size(), first, last);
    }
}

// ---------------------------------------------------------------- the end of a recording
static void testEnd(const Signal& s) {
    struct { double noise, signal, last; } cases[] = {{0.1, 0.02, 15}, {0, 0.012, 7}, {0.0871, 0.02, 15}, {0.1, 0, 0}, {0.003, 0, 0}, {1.4, 0, 0}};   // seconds; ms
    for (auto& c : cases) {
        std::vector<cf32> x = white((size_t)(c.noise * kRate), 9, 0.03f);
        x.insert(x.end(), s.x.begin(), s.x.begin() + (ptrdiff_t)(c.signal * kRate));
        Rx r;
        r.feed(x);
        r.rx.flush(true);
        const std::vector<uint32_t> n = r.numbers(1);
        const double last = n.empty() ? 0 : 1e3 * n.back() / s.packetRate;
        printf("%.0f ms of noise, %.0f ms of signal, the end: %d locks, %zu packets, up to %.1f ms\n", 1e3 * c.noise, 1e3 * c.signal, r.locks.load(), n.size(), last);
        if (c.signal > 0) CHECK(!n.empty() && 1e3 * n.front() / s.packetRate < 1 && last > c.last, "end after %.0f ms: %zu packets, up to %.1f ms", 1e3 * (c.noise + c.signal), n.size(), last);
        else CHECK(r.locks == 0, "end after %.0f ms of noise: %d locks", 1e3 * c.noise, r.locks.load());
    }
}

// ---------------------------------------------------------------- a burst that ends within the second look, then noise about as strong as the signal
static void testBurst() {
    const Signal s = makeSignal(1, 0.011, kSampleRate, 0, 0);
    for (unsigned seed = 1; seed <= 6; seed++) {
        std::vector<cf32> x = s.x;
        append(x, white((size_t)(0.1 * kSampleRate), seed, 0.13f));
        Rx r(kSampleRate);
        r.feed(x);
        r.rx.flush();
        const std::vector<uint32_t> n = r.numbers(1);
        printf("a burst of 11 ms, noise %u after it: %d locks, %zu packets\n", seed, r.locks.load(), n.size());
        CHECK(!n.empty() && 1e3 * n.front() / s.packetRate < 1, "burst %u: %zu packets", seed, n.size());
    }
}

// ---------------------------------------------------------------- the search never agrees with itself
// each window of the search has a signal, its carrier 0.3 carrier spacings beside the one before; then a steady signal
static void testKept() {
    const Signal s = makeSignal(1, 0.08, kSampleRate, 0, 0);
    const size_t window = 17 * 4160, pieces = 80;
    std::vector<cf32> x;
    for (size_t i = 0; i < pieces; i++)
        for (size_t k = 0; k < window; k++) {
            const double a = kPi2 * std::fmod(0.3 * (double)i / 4096 * (double)k, 1.0);
            x.push_back(s.x[window + k] * cf32((float)std::cos(a), (float)std::sin(a)));
        }
    Rx r(kSampleRate);
    uint64_t most = 0;
    for (size_t i = 0; i < x.size(); i += window) { r.feed({x.begin() + (ptrdiff_t)i, x.begin() + (ptrdiff_t)(i + window)}); most = std::max(most, r.now().keptInput); }
    const int locks = r.locks;
    r.feed(s.x);
    r.rx.flush();
    const std::vector<uint32_t> n = r.numbers(1);
    printf("pairs that disagree: at most %llu samples kept of %zu, %d locks, then %zu packets\n", (unsigned long long)most, x.size(), locks, n.size());
    CHECK(locks == 0, "pairs that disagree: %d locks", locks);
    CHECK(most < 14 * window, "pairs that disagree: %llu samples kept", (unsigned long long)most);
    CHECK(!n.empty() && 1e3 * n.front() / s.packetRate < 1 && n.size() == n.back() - n.front() + 1, "after them: %zu packets, the first is %u", n.size(), n.empty() ? 0 : n.front());
}

// ---------------------------------------------------------------- a fade of 50 ms
static void testFade(const Signal& s) {
    const size_t at = (size_t)(0.06 * kRate), len = (size_t)(0.05 * kRate);
    for (int moved = 0; moved < 2; moved++) {   // the second time the signal returns 1500 samples later in its frame
        std::vector<cf32> x(s.x.begin(), s.x.begin() + (ptrdiff_t)at);
        const size_t onAir = x.size();
        append(x, white(len, 3, 0.03f));
        x.insert(x.end(), s.x.begin() + (ptrdiff_t)(at + len + (moved ? 1500 : 0)), s.x.end());
        Rx r;
        r.feed({x.begin(), x.begin() + (ptrdiff_t)onAir});
        const Dvbc2Telemetry before = r.now();
        r.feed({x.begin() + (ptrdiff_t)onAir, x.begin() + (ptrdiff_t)(onAir + len)});
        const Dvbc2Telemetry during = r.now();
        r.feed({x.begin() + (ptrdiff_t)(onAir + len), x.end()});
        const Dvbc2Telemetry after = r.now();
        uint32_t back = 0;
        const double end = 1e3 * (double)(at + len) / kRate;
        for (uint32_t n : r.numbers(1)) if (1e3 * n / s.packetRate > end) { back = n; break; }
        printf("fade %d: state %d, %d, %d, first packet after the fade from %.1f ms\n", moved, before.state, during.state, after.state, 1e3 * back / s.packetRate);
        CHECK(before.state == 4 && during.state == 0 && after.state == 4, "fade %d: states %d %d %d", moved, before.state, during.state, after.state);
        CHECK(back > 0 && 1e3 * back / s.packetRate < 210, "fade %d: the first packet after it is from %.1f ms, the next frame starts at 204 ms", moved, 1e3 * back / s.packetRate);
    }
}

// ---------------------------------------------------------------- nothing of the old reception is left
static void testRestart(const Signal& s) {
    const Signal old = makeSignal(2, 0.25, kRate, -21000, -30);
    const std::vector<cf32> tail(old.x.begin(), old.x.begin() + (ptrdiff_t)(0.06 * kRate + 777));
    const std::vector<cf32> part(s.x.begin(), s.x.begin() + (ptrdiff_t)(0.3 * kRate));
    std::vector<cf32> moved = part;
    shift(moved, 140e3);
    const char* names[] = {"reset", "retune", "signal offset"};
    for (int k = 0; k < 3; k++) {
        const std::vector<cf32>& x = k == 2 ? moved : part;
        Rx a(kRate, 0, k == 1 ? kTune + 3000 : kTune), b(kRate, k == 2 ? 140e3 : 0);
        a.feed(old.x);
        const Dvbc2Telemetry t = a.now();
        CHECK(k == 1 || !a.numbers(2).empty(), "%s: the old signal was not received", names[k]);
        CHECK(t.state > 0, "%s: no lock on the old signal", names[k]);
        a.feed(tail, 100000);         // still in the queue
        if (k == 0) a.rx.reset(); else if (k == 1) a.rx.setCenterHz(kTune * kCarrierSpacingHz); else a.rx.setSignalOffset(140e3);
        a.feed(x);
        b.feed(x);
        const Dvbc2Telemetry ta = a.now(), tb = b.now();
        const std::vector<uint32_t> na = a.numbers(1), nb = b.numbers(1);
        printf("%s: %zu packets, a new receiver %zu\n", names[k], na.size(), nb.size());
        CHECK(!nb.empty() && na == nb, "%s: %zu packets, a new receiver gives %zu", names[k], na.size(), nb.size());
        CHECK(ta.packets == tb.packets && ta.l1Good == tb.l1Good && ta.blocksOk == tb.blocksOk && ta.blocksBad == tb.blocksBad && ta.syncLosses == tb.syncLosses,
              "%s: counters %llu %llu %llu, a new receiver %llu %llu %llu", names[k], (unsigned long long)ta.packets, (unsigned long long)ta.l1Good, (unsigned long long)ta.blocksOk,
              (unsigned long long)tb.packets, (unsigned long long)tb.l1Good, (unsigned long long)tb.blocksOk);
        CHECK(ta.cfoHz == tb.cfoHz && ta.clockPpm == tb.clockPpm && ta.merDb == tb.merDb, "%s: %.3f Hz %.4f ppm %.4f dB, a new receiver %.3f %.4f %.4f", names[k],
              ta.cfoHz, ta.clockPpm, ta.merDb, tb.cfoHz, tb.clockPpm, tb.merDb);
    }
}

// ---------------------------------------------------------------- the size of the blocks
static void testBlocks(const Signal& s) {
    std::vector<cf32> x = white((size_t)(0.05 * kRate), 4, 0.03f);
    append(x, {s.x.begin(), s.x.begin() + (ptrdiff_t)(0.25 * kRate)});
    std::vector<uint8_t> want;
    double cfo = 0, ppm = 0;
    for (size_t block : {(size_t)8192, (size_t)333, (size_t)10007, (size_t)262144, x.size()}) {
        Rx r;
        r.feed(x, block);
        const Dvbc2Telemetry t = r.now();
        if (want.empty()) { want = r.out; cfo = t.cfoHz; ppm = t.clockPpm; }
        printf("blocks of %zu: %zu packets, %.4f Hz, %.5f ppm\n", block, r.out.size() / 188, t.cfoHz, t.clockPpm);
        CHECK(!r.out.empty() && r.out == want, "blocks of %zu: %zu packets, not the %zu of 8192", block, r.out.size() / 188, want.size() / 188);
        CHECK(t.cfoHz == cfo && t.clockPpm == ppm, "blocks of %zu: %.5f Hz %.6f ppm against %.5f %.6f", block, t.cfoHz, t.clockPpm, cfo, ppm);
    }
}

// ---------------------------------------------------------------- broken samples
static void testBroken(const Signal& s) {
    const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
    struct { const char* name; cf32 v; } kinds[] = {{"NaN", {nan, nan}}, {"infinite", {-inf, 0.f}}, {"huge", {3e30f, -3e30f}}};
    for (auto& k : kinds) {
        std::vector<cf32> x = white((size_t)(0.05 * kRate), 4, 0.03f);
        const size_t start = x.size();
        append(x, {s.x.begin(), s.x.begin() + (ptrdiff_t)(0.3 * kRate)});
        for (size_t i = 1000; i < 1200; i++) x[i] = k.v;                       // in the noise
        x[start + (size_t)(0.03 * kRate)] = k.v;                               // one sample in the first frame, a run in the second
        for (size_t i = 0; i < 300; i++) x[start + (size_t)(0.24 * kRate) + i] = k.v;
        Rx r;
        r.feed(x);
        const Dvbc2Telemetry t = r.now();
        const std::vector<uint32_t> n = r.numbers(1);
        const double part = n.empty() ? 0 : (double)n.size() / (n.back() + 1);
        printf("%s samples: %zu packets, %.3f of all, state %d\n", k.name, n.size(), part, t.state);
        CHECK(t.state == 4 && part > 0.97 && n.back() / s.packetRate > 0.27, "%s samples: state %d, %.3f of the packets", k.name, t.state, part);
        CHECK(std::isfinite(t.cfoHz) && std::isfinite(t.clockPpm) && std::isfinite(t.merDb), "%s samples: telemetry", k.name);
    }
}

// ---------------------------------------------------------------- configure() while other threads feed and wait
// ends the program when what it guards has not finished in time (a call that never returns cannot be joined)
[[noreturn]] static void endNow() {
#ifdef _WIN32
    TerminateProcess(GetCurrentProcess(), 1);   // on GitHub the hang was reported, but _Exit() did not end the program: it ran into the limit of 1500 s
#endif
    std::_Exit(1);
}
struct Watchdog {
    std::atomic<bool> done{false};
    std::atomic<int> step{0};          // how far the test got, for the report
    std::thread th;
    // secs is the time without a step: beside other programs Windows gives a waiting thread its turn only every 80 to 400 ms, so that the 300
    // rounds of testWaiting() take a minute there with nothing hanging (run 53054016178; "hangs at step 172" and "204" of 600 were 20 s in all)
    Watchdog(const char* what, int secs) : th([this, what, secs] {
        auto end = std::chrono::steady_clock::now() + std::chrono::seconds(secs);
        int seen = 0;
        while (!done) {
            if (const int now = step; now != seen) { seen = now; end = std::chrono::steady_clock::now() + std::chrono::seconds(secs); }
            if (std::chrono::steady_clock::now() > end) { printf("FAIL %s: hangs at step %d\n", what, step.load()); fflush(stdout); endNow(); }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }) {}
    ~Watchdog() { done = true; th.join(); }
};
static void testConfigure() {
    const std::vector<cf32> x = white(200000, 7);         // long blocks: configure() mostly comes while one is being copied into the queue
    Watchdog dog("feed() during configure()", 60);
    Rx r;
    std::atomic<bool> stop{false};
    std::atomic<int> turn{0}, calls{0};
    std::thread other([&] {
        for (int seen = 0, n = 0; !stop;) {               // at most 20 blocks for each configure(): the queue is never full
            if (turn != seen) { seen = turn; n = 0; }
            if (n < 20) { r.rx.feed(x.data(), x.size()); n++; calls++; } else std::this_thread::yield();
        }
    });
    for (int i = 0; i < 50; i++) {
        const int before = calls;
        turn++;
        while (calls < before + 2) std::this_thread::yield();
        r.rx.configure(i % 2 ? kRate : kSampleRate);
        dog.step = i + 1;
        CHECK(r.rx.ready(), "configure() %d: not ready", i);
    }
    stop = true;
    other.join();
    const Dvbc2Telemetry t = r.now();
    CHECK(t.state == 0 && r.out.empty(), "configure() during feed(): state %d, %zu bytes", t.state, r.out.size());
    printf("configure() during feed(): %d blocks\n", calls.load());
}

static void testWaiting() {
    const std::vector<cf32> x = white(20000, 7);
    for (int feeding = 0; feeding < 2; feeding++) {   // flush() with input waiting; a blocking feed() with a full queue
        Watchdog dog(feeding ? "feed() across configure()" : "flush() across configure()", 20);
        Dvbc2Receiver rx;
        rx.setBlocking(true);
        rx.configure(kRate);
        std::atomic<bool> stop{false};
        std::atomic<int> calls{0};
        std::thread other([&] {
            while (!stop) { rx.feed(x.data(), x.size()); if (!feeding) rx.flush(); calls++; }
        });
        for (int i = 0; i < 300; i++) {
            const int seen = calls;
            dog.step = 2 * i;                             // even: within configure()
            rx.configure(i % 50 == 49 ? 1e6 : kRate);     // now and then one that cannot be received
            dog.step = 2 * i + 1;                         // odd: flush() does not return
            while (feeding == 0 && calls == seen) std::this_thread::yield();
        }
        stop = true;
        rx.configure(kRate);
        other.join();
        printf("%s across configure(): %d calls\n", feeding ? "feed()" : "flush()", calls.load());
    }
}

// flush() while other threads never stop feeding (blocks of 10 ms take the receiver longer than they take to feed, so its queue stays full): only what was queued before the call is waited for
static void testFlushWhileFeeding() {
    const std::vector<cf32> x = white(100000, 7);
    Watchdog dog("flush() while other threads feed", 20);
    Rx r;
    std::atomic<bool> stop{false};
    std::atomic<int> calls{0};
    std::vector<std::thread> others;
    for (int i = 0; i < 4; i++) others.emplace_back([&] { while (!stop) { r.rx.feed(x.data(), x.size()); calls++; } });
    while (calls < 100) std::this_thread::yield();       // the queue holds 64
    for (int i = 0; i < 5; i++) { r.rx.flush(i == 4); dog.step = i + 1; }
    stop = true;
    for (std::thread& t : others) t.join();
    printf("flush() while other threads feed: %d blocks\n", calls.load());
}

int main() {
    testLargeFirst();
    const Signal s = makeSignal(1, 0.4);
    testNoise();
    testStart();
    testDrift(s);
    testDriftWaiting();
    testEnd(s);
    testBurst();
    testKept();
    testFade(s);
    testRestart(s);
    testBlocks(s);
    testBroken(s);
    testConfigure();
    testWaiting();
    testFlushWhileFeeding();
    printf("%s (%d failures)\n", g_fail ? "FAILED" : "OK", g_fail);
    return g_fail ? 1 : 0;
}
