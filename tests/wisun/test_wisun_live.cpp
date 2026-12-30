// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Wi-SUN receiver on what a radio does: several channels at once, any block size, restarts, broken samples, silence, carriers.
#include "dect2/wisun/wisun_gen.h"
#include "dect2/wisun/wisun_rx.h"
#include "dect2/wisun/wisun_tel.h"
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>
using namespace dect2;
static int fails = 0;
// The message is glued to a literal: a format that is not a string literal does not compile
#define CHECK(c, fmt, ...) do { if (!(c)) { printf("FAIL line %d: " fmt "\n", __LINE__ __VA_OPT__(,) __VA_ARGS__); fails++; } } while (0)   // Flawfinder: ignore (the format is a literal)

using Signal = std::vector<cf32>;

// Frames one after the other on one channel, each with its own last byte
static std::vector<WisunGenFrame> framesOn(double mhz, int count, int bitRate = 150000, double gapSec = 0.004) {
    const std::vector<WisunGenFrame> sched = wisunTestSchedule(921.5, 6.0);
    std::vector<WisunGenFrame> out;
    for (int i = 0; i < count; i++) {
        WisunGenFrame f = sched[(size_t)i % sched.size()];
        f.mhz = mhz; f.bitRate = bitRate; f.modIndex = bitRate == 50000 ? 1 : 0.5; f.gapSec = gapSec; f.ampScale = 1; f.cfoHz = 0;
        f.mpdu.push_back((uint8_t)(i + (int)std::lround(mhz * 10)));
        out.push_back(f);
    }
    return out;
}
// Adds the frames to the signal, the first of them leadSec into it
static void add(Signal& s, const std::vector<WisunGenFrame>& frames, double leadSec, double snrDb = 99, double rate = 4e6, double center = 921.5) {
    WisunGenConfig c;
    c.rate = rate; c.centerMhz = center; c.snrDb = snrDb; c.amp = 0.05; c.leadSec = leadSec; c.loop = false; c.seed = 5; c.frames = frames;
    WisunGenerator g(c);
    Signal x(s.size());
    g.generate(x.data(), x.size());
    for (size_t i = 0; i < s.size(); i++) s[i] += x[i];
}
static void feed(WisunReceiver& rx, const Signal& s, size_t block = 65536) {
    for (size_t i = 0; i < s.size(); i += block) rx.feed(s.data() + i, std::min(block, s.size() - i));
}
static WisunTelemetry report(WisunReceiver& rx) {
    rx.flush();
    WisunTelemetry t;
    rx.telemetry(t, 0);
    return t;
}
static WisunTelemetry run(const Signal& s, double rate = 4e6, size_t block = 65536) {
    WisunReceiver rx;
    rx.setCenterHz(921.5e6);
    rx.configure(rate);
    feed(rx, s, block);
    return report(rx);
}
// Everything the receiver measured, to compare two runs
static std::string text(const WisunTelemetry& t) {
    std::string s = std::to_string(t.blocksOk) + " ok " + std::to_string(t.blocksBad) + " bad " + std::to_string(t.bursts) + " bursts";
    for (const auto& f : t.log) {
        char b[120];
        snprintf(b, sizeof b, "\n%.7f s %.1f MHz %d bit/s %.4f dB %.4f dB", f.sec, f.mhz, f.bitRate, (double)f.rssi, (double)f.snrDb);
        s += b;
    }
    return s;
}
static int onChannel(const WisunTelemetry& t, double mhz) {
    for (size_t i = 0; i < t.chanMhz.size(); i++) if (std::fabs(t.chanMhz[i] - mhz) < 1e-6) return (int)t.perChannel[i];
    return 0;
}

static void severalChannels() {
    for (const double apartMs : {0.0, 0.5, 2.5}) {   // two different frames that start within 3 ms
        Signal s(200000);
        add(s, framesOn(920.6, 1), 0.005);
        add(s, framesOn(922.2, 1), 0.005 + apartMs * 1e-3);
        const WisunTelemetry t = run(s);
        CHECK(onChannel(t, 920.6) == 1 && onChannel(t, 922.2) == 1 && t.blocksOk == 2, "two channels %.1f ms apart: %llu frames", apartMs, (unsigned long long)t.blocksOk);
    }
    {   // the same frame seen on two channels (a mirror image): one frame
        Signal s(200000);
        std::vector<WisunGenFrame> f = framesOn(920.6, 1);
        add(s, f, 0.005);
        f[0].mhz = 922.2;
        add(s, f, 0.005);
        const WisunTelemetry t = run(s);
        CHECK(t.blocksOk == 1, "one frame on two channels: %llu frames", (unsigned long long)t.blocksOk);
    }
    {   // 30 channels at once (dropped counts the channels between them, which see the frames' skirts)
        Signal s(600000);
        for (int k = 0; k < 30; k++) add(s, framesOn(915.8 + 0.4 * k, 1), 0.005 + 1e-4 * (k % 5), 99, 20e6);
        const WisunTelemetry t = run(s, 20e6);
        CHECK(t.blocksOk == 30, "30 channels at once: %llu frames", (unsigned long long)t.blocksOk);
    }
}

static Signal traffic(double rate = 4e6, double center = 921.5) {
    Signal s((size_t)(0.1 * rate));
    add(s, framesOn(920.6, 8), 0.003, 20, rate, center);
    add(s, framesOn(921.8, 5, 50000), 0.004, 99, rate, center);
    return s;
}

static void blockSizes() {
    const Signal s = traffic();
    const WisunTelemetry whole = run(s, 4e6, s.size());
    CHECK(whole.blocksOk == 13, "%llu of 13 frames", (unsigned long long)whole.blocksOk);
    for (const size_t block : {(size_t)1, (size_t)7, (size_t)399, (size_t)4096, (size_t)65536}) {
        const WisunTelemetry t = run(s, 4e6, block);
        CHECK(text(t) == text(whole), "blocks of %zu:\n%s\nnot\n%s", block, text(t).c_str(), text(whole).c_str());
    }
}

static void restarts() {
    const Signal first = traffic(), again = traffic(4e6, 921.3), faster = traffic(5e6);
    // cut inside a frame, with frames being read on both channels
    const Signal cut(first.begin(), first.begin() + 180000);
    for (int what = 0; what < 3; what++) {
        const double rate = what == 2 ? 5e6 : 4e6, center = what == 1 ? 921.3e6 : 921.5e6;
        const Signal& s = what == 2 ? faster : what == 1 ? again : first;
        WisunReceiver rx, fresh;
        rx.setCenterHz(921.5e6);
        rx.configure(4e6);
        for (int k = 0; k < (what == 0 ? 40 : 1); k++) {   // often: nothing of a cut frame stays behind
            feed(rx, cut);
            if (what == 0) rx.reset();
        }
        if (what == 1) rx.setCenterHz(center);
        if (what == 2) rx.configure(rate);
        rx.clearResults();
        feed(rx, s);
        fresh.setCenterHz(center);
        fresh.configure(rate);
        feed(fresh, s);
        const WisunTelemetry a = report(rx), b = report(fresh);
        CHECK(b.blocksOk == 13, "restart %d: %llu of 13 frames", what, (unsigned long long)b.blocksOk);
        CHECK(text(a) == text(b), "restart %d:\n%s\nnot\n%s", what, text(a).c_str(), text(b).c_str());
    }
}

static void brokenSamples() {
    Signal s = traffic();
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    const cf32 bad[] = {{nan, 0}, {0, nan}, {inf, 0}, {0, -inf}, {1e30f, 1e30f}, {-3e38f, 0}};
    for (size_t i = 0; i < 2000; i++) s[i] = bad[i % 6];                      // before the first frame
    for (size_t i = 20000, k = 0; i < s.size(); i += 20011, k++) s[i] = bad[k % 6];   // one now and then, in the frames too
    const WisunTelemetry t = run(s);
    CHECK(t.blocksOk == 13, "broken samples: %llu of 13 frames", (unsigned long long)t.blocksOk);
    CHECK(std::isfinite(t.levelDb) && std::isfinite(t.snrDb) && std::isfinite(t.cfoHz), "broken samples: level %f, SNR %f, offset %f", (double)t.levelDb, (double)t.snrDb, (double)t.cfoHz);
    // one far above full scale that is still a number: frames arrive again 0.2 s later
    Signal h((size_t)(0.25 * 4e6));
    add(h, framesOn(921.0, 2), 0.2, 20);
    h[100] = {1e7f, -1e7f};
    const WisunTelemetry a = run(h);
    CHECK(a.blocksOk == 2, "after a huge sample: %llu of 2 frames", (unsigned long long)a.blocksOk);
}

static void afterQuiet() {
    for (const double snr : {99.0, 15.0}) {   // a second of nothing at all, a second of noise
        Signal s((size_t)(1.03 * 4e6));
        add(s, framesOn(921.0, 2), 1.0, snr);
        const WisunTelemetry t = run(s);
        printf("  after a second at %.0f dB: %llu bursts\n", snr, (unsigned long long)t.bursts);
        CHECK(t.bursts <= 15, "after a second at %.0f dB: %llu bursts", snr, (unsigned long long)t.bursts);
        CHECK(t.blocksOk == 2 && t.blocksBad == 0, "after a second at %.0f dB: %llu of 2 frames", snr, (unsigned long long)t.blocksOk);
    }
}

static void carriers() {
    for (const double onSec : {0.0, 0.015})   // there from the start; switched on 15 ms before the first frame
        for (const double hz : {-300e3, 0.0}) {   // 200 kHz below the channel (921.4 MHz: 100 kHz below the centre), and the radio's own DC
            const double amp = hz == 0 ? 0.025 : 0.2;     // 100 kHz beside the channel: 6 dB weaker than the frames, 200 kHz: 12 dB stronger
            Signal s(500000);
            add(s, framesOn(921.4, 6, 150000), 0.03, 20);
            for (size_t i = (size_t)(onSec * 4e6); i < s.size(); i++) s[i] += std::polar((float)amp, (float)(2 * 3.14159265358979 * std::remainder(hz / 4e6 * (double)i, 1.0)));
            const WisunTelemetry t = run(s);
            CHECK(onChannel(t, 921.4) == 6, "carrier at %.0f kHz from %.2f s: %d of 6 frames", hz / 1e3, onSec, onChannel(t, 921.4));
        }
}

// A far node answers a near one on the same channel: the weak frame comes a millisecond after one 50 dB stronger
static void weakAfterStrong() {
    for (const double gap : {0.001, 0.004}) {
        std::vector<WisunGenFrame> f = framesOn(921.4, 12, 150000, gap);
        for (size_t i = 1; i < f.size(); i += 2) f[i].ampScale = 0.00316;
        Signal s(900000);
        add(s, f, 0.01, 65);
        const WisunTelemetry t = run(s);
        CHECK(onChannel(t, 921.4) == 12, "strong and weak in turn, %.0f ms between: %d of 12 frames", gap * 1e3, onChannel(t, 921.4));
    }
}

// Below the mode's lowest rate nothing is received, and nothing breaks; at the lowest rate all is
static void lowRates() {
    for (const double rate : {20e3, 60e3, 96e3, 192e3, 250e3, 300e3, 301e3, 400e3, wisunTuning().minSampleRate}) {
        Signal s((size_t)(rate * 0.15));
        add(s, framesOn(921.4, 4, 50000), 0.02, 25, rate, 921.4);
        WisunReceiver rx;
        rx.setCenterHz(921.4e6);
        rx.configure(rate);
        feed(rx, s);
        const WisunTelemetry t = report(rx);
        if (rate >= wisunTuning().minSampleRate) CHECK(onChannel(t, 921.4) == 4, "input of %.0f kHz: %d of 4 frames", rate / 1e3, onChannel(t, 921.4));
    }
}

int main() {
    severalChannels();
    blockSizes();
    restarts();
    brokenSamples();
    afterQuiet();
    carriers();
    weakAfterStrong();
    lowRates();
    if (fails) printf("wisun live: %d FAILED\n", fails);
    else printf("wisun live: all passed\n");
    return fails ? 1 : 0;
}
