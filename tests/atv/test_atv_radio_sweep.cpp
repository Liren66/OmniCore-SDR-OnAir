// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV receiver against the radios and transmitters of issue #239 (an Airspy R2 at 10 Msps looking at a HackRF transmitting analogue TV):
// the sample rates and tuning errors such a pair gives. The signal is a PAL/SECAM/NTSC test card for the usual systems, the channel is shifted
// by the tuning error, the spectrum may be mirrored (I and Q swapped), and the level is low. Every line printed is a result of the report.
#include "dect2/atv/atv_testkit.h"
#include "dect2/dsp/resampler.h"
#include "../common/jobs.h"
#include "../common/test_long.h"
#include <atomic>
#include <cmath>
#include <cstdio>

using namespace dect2;
using namespace dect2::atvkit;
using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

struct Case { const char* name; int sys, col; double rate, cfo; bool mirror; double scale; bool mustLock; bool quick = false; };   // quick: in the default run

int main() {
    const Case cases[] = {
        {"G 10 Msps centred", kAtvG, kAtvPal, 10e6, 0, false, 1.0, true},
        {"G 10 Msps mirrored", kAtvG, kAtvPal, 10e6, 0, true, 1.0, true, true},
        {"G 10 Msps +-0.5 MHz", kAtvG, kAtvPal, 10e6, 5e5, false, 1.0, true},
        {"G 10 Msps -0.5 MHz", kAtvG, kAtvPal, 10e6, -5e5, false, 1.0, true},
        {"G 10 Msps +1 MHz", kAtvG, kAtvPal, 10e6, 1e6, false, 1.0, true, true},
        {"G 10 Msps -1 MHz", kAtvG, kAtvPal, 10e6, -1e6, false, 1.0, true, true},
        {"G 10 Msps tuned to the vision carrier", kAtvG, kAtvPal, 10e6, 2.75e6, false, 1.0, false},
        {"G 10 Msps tuned to the vision carrier, mirrored", kAtvG, kAtvPal, 10e6, 2.75e6, true, 1.0, false},
        {"G 10 Msps low level", kAtvG, kAtvPal, 10e6, 0, false, 0.05, true, true},
        {"I 10 Msps centred", kAtvI, kAtvPal, 10e6, 0, false, 1.0, true},
        {"I 10 Msps -0.5 MHz", kAtvI, kAtvPal, 10e6, -5e5, false, 1.0, true, true},
        {"D/K 10 Msps centred", kAtvDK, kAtvPal, 10e6, 0, false, 1.0, true},
        {"D/K 10 Msps SECAM", kAtvDK, kAtvSecam, 10e6, 0, false, 1.0, true, true},
        {"B 10 Msps centred", kAtvB, kAtvPal, 10e6, 0, false, 1.0, true},
        {"M 10 Msps NTSC", kAtvM, kAtvNtsc, 10e6, 0, false, 1.0, true, true},
        {"G 8 Msps centred", kAtvG, kAtvPal, 8e6, 0, false, 1.0, true, true},
        {"G 16 Msps centred", kAtvG, kAtvPal, 16e6, 0, false, 1.0, true},
        {"G 20 Msps centred", kAtvG, kAtvPal, 20e6, 0, false, 1.0, true, true},
    };
    // the default run: one case of each system, colour, rate end and impairment, 2 s each (the lock comes within 1 s, test_atv_rx); ONAIR_TEST_LONG=1 all, 4 s
    for (const Case& c : cases) {
        if (!testLong() && !c.quick) continue;
        AtvGenConfig g; g.sys = c.sys; g.colour = c.col; g.cnrDb = 35; g.rate = std::max(c.rate, 10e6); g.cfoHz = c.cfo; g.sound = 4;
        g.rate = c.rate;
        Options o; o.scale = c.scale * 0.5;
        if (c.mirror) o.impair = [](cf32* x, size_t n, uint64_t) { for (size_t i = 0; i < n; i++) x[i] = std::conj(x[i]); };
        const Run r = run(g, testLongPick(2.0, 4.0), o);
        jprintf("%-50s state %d %-16s carrier %+.0f Hz  lock after %d ms  fields ok %llu\n", c.name, r.tel.state, r.tel.system.empty() ? "-" : r.tel.system.c_str(),
                r.tel.visionHz, r.lockedAfterMs, (unsigned long long)r.tel.blocksOk);
        if (c.mustLock) CHECK(r.tel.state == 2, "%s: no lock (state %d)", c.name, r.tel.state);
    }
    // Radios slower than the channel: the picture from what they show of it, tuned as atvCentreHz() says. Generated at a multiple of their rate.
    struct Slow { const char* name; int sys, col; double rate; int times; bool mirror, colour, sound, quick; };
    const Slow slow[] = {
        {"G on 2.4 Msps", kAtvG, kAtvPal, 2.4e6, 4, false, false, false, true},
        {"M on 2.048 Msps, mirrored", kAtvM, kAtvNtsc, 2.048e6, 5, true, false, false, true},
        {"L on 2.4 Msps", kAtvL, kAtvSecam, 2.4e6, 4, false, false, false, false},
        {"I on 3.2 Msps", kAtvI, kAtvPal, 3.2e6, 3, false, false, false, false},
        {"M on 6 Msps, whole", kAtvM, kAtvNtsc, 6e6, 2, false, true, true, true},
        {"G on 6 Msps, no sound", kAtvG, kAtvPal, 6e6, 2, false, true, false, false},
    };
    for (const Slow& c : slow) {
        if (!testLong() && !c.quick) continue;
        const double width = c.sys == kAtvM ? 6e6 : 8e6;
        AtvGenConfig g; g.sys = c.sys; g.colour = c.col; g.cnrDb = 35; g.rate = c.rate * c.times; g.sound = 4;
        g.cfoHz = -(atvCentreHz(-width / 2, width, c.rate));
        AtvGenerator gen(g);
        RationalResampler down;
        CHECK(down.configure(g.rate, c.rate), "%s: no resampler", c.name);
        AtvReceiver rx;
        rx.setSilent(true);
        size_t heard = 0;
        rx.setAudioTap([&](const float*, const float*, size_t n) { heard += n; });
        rx.configure(c.rate);
        CHECK(rx.ready(), "%s: the receiver refuses the rate", c.name);
        AtvTelemetry t;
        std::vector<cf32> buf(65536), out;
        for (size_t done = 0; done < (size_t)(3.0 * g.rate); done += buf.size()) {
            gen.generate(buf.data(), buf.size());
            if (c.mirror) for (cf32& v : buf) v = std::conj(v);
            out.clear();
            down.process(buf.data(), buf.size(), out);
            rx.feed(out.data(), out.size());
            rx.telemetry(t, 0);
        }
        jprintf("%-50s state %d lines %d colour %d sound %d  carrier %+.0f Hz  fields ok %llu\n", c.name, t.state, t.lines, (int)t.colour, (int)t.soundPresent, t.visionHz, (unsigned long long)t.blocksOk);
        CHECK(t.state == 2, "%s: no lock (state %d)", c.name, t.state);
        CHECK(t.lines == (c.sys == kAtvM ? 525 : 625), "%s: %d lines", c.name, t.lines);
        CHECK(t.colour == c.colour, "%s: colour %d", c.name, (int)t.colour);
        CHECK(t.soundPresent == c.sound, "%s: sound %d", c.name, (int)t.soundPresent);
    }
    // a slow radio changes to NBTV and back while it runs: the samples are taken as they are, then interpolated again
    {
        AtvReceiver rx; rx.setSilent(true); rx.configure(2.4e6);
        std::vector<cf32> z(24000, cf32(0.001f, 0));
        for (int m : {0, 2, 0, 1, 0}) { rx.setModulation(m); for (int k = 0; k < 5; k++) rx.feed(z.data(), z.size()); CHECK(rx.ready() == (m != 1), "2.4 Msps, modulation %d: ready %d", m, (int)rx.ready()); }
    }
    return fails ? 1 : 0;
}
