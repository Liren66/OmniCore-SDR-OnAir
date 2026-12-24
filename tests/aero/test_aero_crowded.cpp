// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Inmarsat Aero: a 10500 bit/s P channel in a crowded band. Ten strong narrow carriers (a busy 600 / 1200 bit/s group, or plain CW)
// sit in the capture next to the 10500 bit/s channel, which spreads its power over ~10 kHz and so shows a far lower peak. The receiver
// must still find it, find its rate on its own and decode it, with a carrier offset, at low Eb/N0, and with the carriers
// arriving before it. Also: noise alone gives no channels.
#include "dect2/aero/aero_gen.h"
#include "dect2/aero/aero_rx.h"
#include <cmath>
#include <cstdio>
#include <vector>
using namespace dect2;
#include "../common/jobs.h"
#include "../common/test_long.h"

static std::atomic<int> fails{0};
using testjobs::jprintf;
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL line %d: ", __LINE__); jprintf(__VA_ARGS__); jprintf("\n"); fails++; } } while (0)

static void run(const char* name, double rate, double ebn0, double cfo, int nTones, double secs) {
    SynthConfig cfg;
    cfg.mode = 20;
    cfg.modeOpt[0] = 4;               // 10500 bit/s only
    cfg.modeOpt[1] = 9;
    cfg.modeVal[0] = ebn0;
    cfg.cfoHz = cfo;
    AeroSynth syn(cfg, rate);
    AeroReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-aeroTuning().tuneOffsetHz);
    const double sig = syn.noiseSigma();
    const double want = syn.channels()[0].offsetHz + cfo;
    std::vector<double> f, ph(nTones, 0.0), amp;
    for (int i = 0; i < nTones; i++) {
        double o = -1.4e6 + i * (2.8e6 / nTones) + 7300;
        if (std::fabs(o - (want - aeroTuning().tuneOffsetHz)) < 60000) o += 120000;
        f.push_back(o);
        amp.push_back(sig * 4.0);     // far stronger per bin than the OQPSK channel
    }
    std::vector<cf32> buf(65536);
    uint64_t t = 0;
    for (double done = 0; done < secs * rate; done += (double)buf.size()) {
        syn.generate(buf.data(), buf.size());
        // each tone's phase (with its slow wander) exact every 256 samples and a rotating phasor in between: the wander bends the phase by
        // under 1e-8 rad over 256 samples, and a sine and two cosines a tone a sample were a sixth of this test
        constexpr size_t kSeg = 256;
        auto phase = [&](int i, double tm) { return 2 * M_PI * (f[(size_t)i] * tm + 0.4 * std::sin(0.7 * tm + i)); };   // slow phase wander
        for (size_t k0 = 0; k0 < buf.size(); k0 += kSeg) {
            const size_t m = std::min(kSeg, buf.size() - k0);
            const double ta = (double)(t + k0) / rate, tb = (double)(t + k0 + m) / rate;
            for (int i = 0; i < nTones; i++) {
                const double pa = phase(i, ta);
                std::complex<double> z = std::polar(amp[(size_t)i], pa);
                const std::complex<double> w = std::polar(1.0, (phase(i, tb) - pa) / (double)m);
                for (size_t k = k0; k < k0 + m; k++) { buf[k] += cf32((float)z.real(), (float)z.imag()); z *= w; }
            }
        }
        t += buf.size();
        rx.feed(buf.data(), buf.size());
    }
    AeroTelemetry tel;
    rx.telemetry(tel, 0);
    int got = 0;
    for (const auto& c : tel.channels) if (c.bitRate == 10500 && c.state == 3 && std::fabs(c.offsetHz - (want - aeroTuning().tuneOffsetHz + aeroTuning().tuneOffsetHz)) < 5000) got++;
    jprintf("%-34s %zu carriers, 10500 bit/s decoded: %d\n", name, tel.channels.size(), got);
    for (const auto& c : tel.channels) if (c.bitRate == 10500) jprintf("    10500 bit/s %+9.1f Hz Eb/N0 %.1f SUs %llu/%llu\n", c.offsetHz, c.ebn0Db, (unsigned long long)c.susOk, (unsigned long long)c.susBad);
    CHECK(got == 1, "%s: 10500 bit/s channel decoded %d times", name, got);
}

int main() {
    testjobs::Jobs jobs;
    // the channel is found in about 3 s and a 10500 bit/s frame lasts 0.5 s: 10 s by default for the two easy cases (the long run 40 s);
    // the 6 dB case keeps its 50 s (12 s decoded nothing, quick run 42881392517)
    jobs.add([] { run("2.4 Msps, 10 tones, clean", 2.4e6, 12, 0, 10, testLongPick(10, 40)); });
    jobs.add([] { run("4 Msps, 10 tones, cfo +4.3 kHz", 4e6, 10, 4300, 10, testLongPick(10, 40)); });
    jobs.add([] { run("4 Msps, 14 tones, 6 dB", 4e6, 6, -3100, 14, 50); });
    // noise alone: no channel
    jobs.add([] {
        SynthConfig cfg; cfg.mode = 20; cfg.modeOpt[0] = 0; cfg.modeOpt[1] = 3;
        AeroReceiver rx; rx.configure(2.4e6); rx.setSignalOffset(-aeroTuning().tuneOffsetHz);
        std::vector<cf32> buf(65536);
        uint64_t s = 12345;
        auto g = [&]() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (float)((s >> 11) & 0xFFFFFF) / 16777216.f - 0.5f; };
        for (double done = 0; done < testLongPick(8, 30) * 2.4e6; done += (double)buf.size()) {
            for (auto& v : buf) v = cf32(g() * 2, g() * 2);
            rx.feed(buf.data(), buf.size());
        }
        AeroTelemetry tel; rx.telemetry(tel, 0);
        size_t synced = 0;
        for (const auto& c : tel.channels) synced += c.state >= 2;
        CHECK(synced == 0, "noise only: %zu channels in sync", synced);
    });
    jobs.run();
    if (fails) { printf("%d failures\n", fails.load()); return 1; }
    printf("ok\n");
    return 0;
}
