// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow (802.11ah) monitor on a quiet channel (halow_search.h, halow_chain.h): the processor time on noise at 6 Msps, weak frames that come out of
// noise in every channel width and in a sub-channel, the same frames whatever the size of the blocks fed, and samples that are not a number.
//
// The processor time is a ratio, never seconds: the receiver against one ExactResampler (6 to 4 Msps, 8 lobes) over the same samples in the same run, in turns,
// the sum of all turns: Windows counts in steps of 15.6 ms. One such resampler is what a single receive chain needs before it can look at anything; there are more than ten channels to watch.
#include "dect2/common/stable_random.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/halow/halow_gen.h"
#include "dect2/halow/halow_phy.h"
#include "dect2/halow/halow_proto.h"
#include "dect2/halow/halow_rx.h"
#include "dect2/halow/halow_search.h"
#include "dect2/halow/halow_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::halow;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

static constexpr double kRadio = 6e6;

static std::vector<cf32> noise(size_t n, uint32_t seed) {
    std::mt19937 e(seed);
    dect2::normal_distribution<float> d(0.f, 0.02f);
    std::vector<cf32> v(n);
    for (cf32& z : v) { const float a = d(e), b = d(e); z = cf32(a, b); }
    return v;
}

static HalowTelemetry receive(const std::vector<cf32>& v, size_t block) {
    HalowReceiver r;
    r.configure(kRadio);
    for (size_t i = 0; i < v.size(); i += block) r.feed(v.data() + i, std::min(block, v.size() - i));
    r.flush();
    HalowTelemetry t;
    r.telemetry(t, 0);
    return t;
}

static HalowGenFrame dataFrame(int w, int mcs, size_t bytes, double gap) {
    const uint8_t bs[6] = {0x24, 0x0A, 0xC4, 1, 2, 3}, st[6] = {0xB8, 0x27, 0xEB, 4, 5, 6};
    HalowGenFrame f;
    f.psdu = makeDataFrame(bs, st, bytes);
    f.width = w; f.mcs = mcs; f.gapSec = gap;
    return f;
}

static std::vector<cf32> generate(const HalowGenConfig& c, double secs) {
    std::vector<cf32> v((size_t)(secs * c.rate));
    HalowGenerator g(c);
    for (size_t i = 0; i < v.size(); i += 16384) g.generate(v.data() + i, std::min<size_t>(16384, v.size() - i));
    return v;
}

static void processorTime() {
    const std::vector<cf32> v = noise((size_t)(0.5 * kRadio), 7);
    const size_t block = 65536;
    constexpr int kTurns = 8, kAgain = 4;
    double rx = 0, one = 0;
    uint64_t frames = 0;
    std::vector<cf32> out;
    for (int turn = 0; turn < kTurns; turn++) {
        ExactResampler rs;
        rs.configure(kRadio, 4e6, 8);
        out.clear();
        rs.process(v.data(), 1024, out);   // builds its filter
        double t = threadCpuSecs();
        for (int k = 0; k < kAgain; k++) for (size_t i = 0; i < v.size(); i += block) { out.clear(); rs.process(v.data() + i, std::min(block, v.size() - i), out); }
        one += threadCpuSecs() - t;
        HalowReceiver r;
        r.configure(kRadio);
        r.feed(v.data(), 1024);            // builds its chains
        t = threadCpuSecs();
        for (int k = 0; k < kAgain; k++) for (size_t i = 0; i < v.size(); i += block) r.feed(v.data() + i, std::min(block, v.size() - i));
        rx += threadCpuSecs() - t;
        HalowTelemetry tel;
        r.flush();
        r.telemetry(tel, 0);
        frames += tel.blocksOk + tel.blocksBad;
    }
    const double secs = 0.5 * kTurns * kAgain;
    printf("noise at 6 Msps: receiver %.4f, one resampler %.4f s of processor time per second: ratio %.1f\n", rx / secs, one / secs, rx / one);
    // 2.2 - 2.6 with clang and 5.6 - 6.1 with GCC on an Apple processor; 44 - 52 when every chain ran all the time
    CHECK(rx < 16 * one, "the receiver takes %.1f times the processor time of one resampler on noise", rx / one);
    CHECK(frames == 0, "%d frames in noise", (int)frames);
}

// The search reads only bins there are, at every rate and for every width and place: at 2 Msps a 4 MHz channel is wider than the capture
static void searchStaysInside() {
    for (double rate : {2e6, 2.048e6, 2.4e6, 4e6, 6e6, 7.68e6, 20e6, 25e6, 61.44e6})
        for (int w = 0; w < kNumWidths; w++)
            for (double hz : {-30e6, -1e6, 0.0, 0.5e6, 30e6}) {
                HalowSearch s;
                s.configure(rate);
                const int end = s.channelEnd(s.add(hz, w));
                CHECK(end <= s.bins(), "%g Msps, %d MHz wide at %g MHz: bin %d of %d", rate / 1e6, widthMhz(w), hz / 1e6, end, s.bins());
            }
    // and at the lowest rate it still receives
    HalowGenConfig c;
    c.rate = 2e6; c.snrDb = 20; c.seed = 3; c.leadSec = 0.0033;
    c.frames = {dataFrame(W1, 0, 40, 0.003)};
    const std::vector<cf32> v = generate(c, 10 * (halowFrameSeconds(c.frames[0]) + 0.003) + 0.004);
    HalowReceiver r;
    r.configure(c.rate);
    r.feed(v.data(), v.size());
    r.flush();
    HalowTelemetry t;
    r.telemetry(t, 0);
    CHECK(t.blocksOk == 10, "%d of 10 frames at 2 Msps", (int)t.blocksOk);
}

// Single weak frames with 3 ms of noise before each
static void weakFrames() {
    struct Case { const char* name; int w; double off, snrDb; };
    const Case cases[] = {{"1 MHz", W1, 0, 5}, {"2 MHz", W2, 0, 8}, {"4 MHz", W4, 0, 10}, {"1 MHz at +1.5 MHz", W1, 1.5e6, 5}};
    for (const Case& k : cases) {
        HalowGenConfig c;
        c.rate = kRadio; c.seed = 11; c.snrDb = k.snrDb; c.dialOffsetHz = k.off; c.cfoHz = 9e3;
        c.leadSec = 0.0033;
        c.frames = {dataFrame(k.w, 0, 40, 0.003)};
        const HalowTelemetry t = receive(generate(c, 40 * (halowFrameSeconds(c.frames[0]) + 0.003) + 0.004), 65536);
        printf("%s, %g dB in 1 MHz: %d of 40 frames, %d damaged\n", k.name, k.snrDb, (int)t.blocksOk, (int)t.blocksBad);
        CHECK(t.blocksOk + t.blocksBad >= 38, "%s: %d of 40 weak frames noticed", k.name, (int)(t.blocksOk + t.blocksBad));
        CHECK(t.blocksOk >= 28, "%s: %d of 40 weak frames received", k.name, (int)t.blocksOk);
    }
}

// What the frame log says, without the clock on the wall
static std::string logText(const HalowTelemetry& t) {
    std::string s;
    char b[160];
    for (const HlFrame& f : t.log) {
        snprintf(b, sizeof b, "%.9f %d %d %d %d %.6f %.6f %d ", f.sec, f.widthMhz, f.mcs, f.nss, f.len, (double)f.snrDb, (double)f.rssi, (int)f.decoded);
        s += b + f.type + " " + f.bssid + " " + f.info + "\n";
    }
    return s;
}

static void blocksAndBadSamples() {
    HalowGenConfig c;
    c.rate = kRadio; c.snrDb = 16; c.seed = 5;
    c.frames = halowTestSchedule(kRadio);
    std::vector<cf32> v = generate(c, 0.3);
    const HalowTelemetry a = receive(v, 777), b = receive(v, 1000000);
    printf("blocks of 777: %d frames, %d SIG fields; of a million: %d, %d\n", (int)a.blocksOk, (int)a.sigOk, (int)b.blocksOk, (int)b.sigOk);
    CHECK(a.blocksOk >= 10, "%d frames of the schedule", (int)a.blocksOk);
    CHECK(a.blocksOk == b.blocksOk && a.sigOk == b.sigOk && a.preambles == b.preambles, "the size of the blocks changes the counters");
    CHECK(logText(a) == logText(b), "the size of the blocks changes the frames:\n%s---\n%s", logText(a).c_str(), logText(b).c_str());

    // samples that are not a number, infinite or beyond any receiver, for 50 us in the noise before each frame
    HalowGenConfig d;
    d.rate = kRadio; d.snrDb = 25; d.seed = 6; d.leadSec = 0.002;
    d.frames = {dataFrame(W1, 0, 40, 0.002)};
    const double per = halowFrameSeconds(d.frames[0]) + 0.002;
    v = generate(d, 20 * per + 0.003);
    const float odd[4] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(), 1e30f};
    for (int k = 0; k < 20; k++) for (size_t i = 0; i < 300; i++) {
        cf32& z = v[(size_t)((k * per + 0.001) * kRadio) + i];
        z = i & 1 ? cf32(odd[i / 2 % 4], z.imag()) : cf32(z.real(), odd[i / 2 % 4]);
    }
    const HalowTelemetry t = receive(v, 65536);
    printf("samples that are not numbers before each frame: %d of 20 frames, level %.1f dB\n", (int)t.blocksOk, (double)t.levelDb);
    CHECK(t.blocksOk >= 19, "%d of 20 frames after samples that are not numbers", (int)t.blocksOk);
    CHECK(std::isfinite(t.levelDb) && std::isfinite(t.snrDb) && std::isfinite(t.cfoHz), "level %f, SNR %f, offset %f", (double)t.levelDb, (double)t.snrDb, (double)t.cfoHz);
}

int main() {
    processorTime();
    searchStaysInside();
    weakFrames();
    blocksAndBadSamples();
    return testSummary("halow idle");
}
