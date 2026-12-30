// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Issue #1107: a call is listed and saved with the frequency of the channel it was heard on: every digital voice receiver of the session bridge on
// its own, after a retune, through the engine, and with two channels of one span decoded at once.
#include "dect2/dmr/dmr_rx.h"
#include "dect2/dpmr/dpmr_rx.h"
#include "dect2/dstar/dstar_rx.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/engine_testkit.h"
#include "dect2/engine/wide_modes.h"
#include "dect2/fusion/fusion_gen.h"
#include "dect2/fusion/fusion_rx.h"
#include "dect2/m17/m17_rx.h"
#include "dect2/nxdn/nxdn_rx.h"
#include "dect2/p25/p25_rx.h"
#include "dect2/p25p2/p25p2_gen.h"
#include "dect2/p25p2/p25p2_rx.h"
#include "dect2/session/voice_bridge.h"
#include "dect2/t2/t2rx.h"
#include "dect2/voice/voice_monitor.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <thread>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static const double kFs = 2.4e6;
static double gAir = 0;

// every call goes unplayed (held on a target nobody uses): nothing opens a sound device
static voice::Monitor& quiet(const std::string& name) {
    voice::Monitor& m = voice::monitor(name);
    voice::Settings s; s.hold = "NOBODY";
    m.setSettings(s); m.setClock([] { return gAir; }); m.clearHistory();
    return m;
}
static std::vector<uint64_t> savedHz(voice::Monitor& m, const char* mode) {
    gAir += 100; m.housekeep();
    std::vector<uint64_t> v;
    for (const auto& e : m.history()) v.push_back(sess::voicebridge::toSession(e, mode, 0, true).freqHz);
    return v;
}
static size_t count(const std::vector<uint64_t>& v, double hz) { size_t n = 0; for (uint64_t f : v) if (std::fabs((double)f - hz) < 1.0) n++; return n; }

// signal: the next block of 0.1 s at the given rate
using Signal = std::function<void(std::vector<cf32>&)>;
template <class Rx> static void single(const char* mode, double rate, double offset, const Signal& signal) {
    constexpr bool ownMonitor = requires(Rx& r, voice::Monitor* q) { r.setVoiceMonitor(q); };   // P25 phase 2 has only the mode's
    voice::Monitor& m = quiet(ownMonitor ? std::string("hz-") + mode : std::string(mode));
    Rx rx;
    if constexpr (ownMonitor) { rx.setSilent(true); rx.setVoiceMonitor(&m); }
    if constexpr (requires(Rx& r) { r.setSignalOffset(0.0); }) rx.setSignalOffset(offset);
    rx.configure(rate);
    rx.setChannelHz(439.8e6);
    std::vector<cf32> x((size_t)(rate * 0.1));
    for (int b = 0; b < 300; b++) {
        if (b == 150) rx.setChannelHz(439.9125e6);
        signal(x); rx.feed(x.data(), x.size()); gAir += 0.1;
    }
    const auto f = savedHz(m, mode);
    const size_t a = count(f, 439.8e6), z = count(f, 439.9125e6);
    printf("%s: %zu calls, %zu on the first channel, %zu on the second\n", mode, f.size(), a, z);
    CHECK(a > 0 && z > 0 && a + z == f.size(), "%s: calls without the channel's frequency", mode);
}
template <class Rx> static void synth(int stdMode, const char* mode) {
    const ModeTuning* mt = modeTuning(stdMode);
    SynthConfig c; c.mode = stdMode; c.snrDb = 30;
    auto g = makeModeSynth(stdMode, c, kFs);
    CHECK(g != nullptr, "%s: no generator", mode);
    if (g) single<Rx>(mode, kFs, mt ? -mt->tuneOffsetHz : 0.0, [&](std::vector<cf32>& x) { g->generate(x.data(), x.size()); });
}
static Signal looped(std::vector<cf32> s) {
    return [s = std::move(s), at = size_t(0)](std::vector<cf32>& x) mutable { for (auto& v : x) { v = s[at]; at = (at + 1) % s.size(); } };
}

static void wide(int a, const char* mode) {
    voice::Monitor& m = quiet(mode);
    const ModeTuning* mt = modeTuning(a + 1);
    const double off = mt ? -mt->tuneOffsetHz : 0, centre = 453.0e6 - off;
    const double hz[2] = {-87500 + off, 62500 + off};
    std::unique_ptr<ModeSynth> g[2];
    for (int k = 0; k < 2; k++) { SynthConfig c; c.mode = a + 1; c.snrDb = 35; c.cfoHz = hz[k] - off; g[k] = makeModeSynth(a + 1, c, kFs); }
    WideModes wm; wm.setCenterHz(centre); wm.configure(a, kFs, off);
    RxTelemetry t; uint64_t seq = 0;
    std::vector<cf32> sum((size_t)(kFs * 0.1)), tmp(sum.size());
    for (int b = 0; b < 400; b++) {
        std::fill(sum.begin(), sum.end(), cf32(0, 0));
        for (auto& s : g) { s->generate(tmp.data(), tmp.size()); for (size_t i = 0; i < sum.size(); i++) sum[i] += tmp[i] * 0.7f; }
        wm.feed(a, sum.data(), sum.size()); gAir += 0.1;
        wm.telemetry(a, t, seq);
        if (b == 100 || b == 250) for (auto& r : t.wide) if (std::fabs(r.hz - hz[b == 250]) < 1000) wm.setSelected(r.id);   // listen to one, then to the other
    }
    const auto f = savedHz(m, mode);
    const size_t n0 = count(f, centre + hz[0]), n1 = count(f, centre + hz[1]);
    printf("%s, two channels of one span: %zu calls, %zu and %zu\n", mode, f.size(), n0, n1);
    CHECK(n0 > 0 && n1 > 0 && n0 + n1 == f.size(), "%s: wide calls not on their own channel", mode);
}

static void fineTuning() {
    voice::Monitor& m = quiet("hz-fine");
    voice::CallChannel ch; voice::CallInfo c; c.dst = 9;
    const auto frame = [&] { c.carrierHz = ch.at(&m); m.offer(c); gAir += 0.06; };
    ch.set(145.0e6); frame(); frame();
    ch.set(145.0005e6); frame(); frame();
    CHECK(savedHz(m, "dmr") == std::vector<uint64_t>{145000000}, "fine tuning split a call");
    frame();
    CHECK(count(savedHz(m, "dmr"), 145.0005e6) == 1, "the next call did not take the new frequency");
}

static void throughEngine() {
    voice::Monitor& m = quiet("hz-engine");
    Engine e; DeviceInfo dev; TuneSettings t; FileOptions fo;
    const ModeTuning mt = *modeTuning(40);
    t.centerHz = 453.1e6; t.bandwidthMhz = mt.bandwidthMhz; t.sampleRate = mt.sampleRate; t.synth.mode = 40; t.synth.snrDb = 25;
    e.nxdn().setSilent(true); e.nxdn().setVoiceMonitor(&m);
    e.setStandard(40);
    CHECK(e.start(dev, t, fo), "engine start");
    RxTelemetry rx; uint64_t seq = 0;
    enginetest::SignalClock clock(e, 8.0);
    while (clock.on(seq)) { if (e.latestRx(rx, seq)) seq = rx.seq; std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
    e.stop();
    const auto f = savedHz(m, "nxdn");
    printf("engine: %zu calls\n", f.size());
    CHECK(!f.empty() && count(f, 453.1e6) == f.size(), "engine: calls without the tuned frequency");
}

int main() {
    synth<DmrReceiver>(11, "dmr");
    synth<NxdnReceiver>(40, "nxdn");
    synth<P25Receiver>(52, "p25");
    synth<DpmrReceiver>(47, "dpmr");
    synth<DstarReceiver>(35, "dstar");
    std::vector<uint8_t> bits;
    CHECK(fusion::genTransmissionBits(fusion::GenParams(), bits), "ysf: no signal");
    single<FusionReceiver>("ysf", 240000, 0, looped(fusion::modulateC4fm(bits, 240000)));
    synth<M17Receiver>(33, "m17");
    P25p2GenConfig p2;
    P25p2GenCall call; call.channel = 1; call.startSf = 1; call.nSf = 10; call.src = 1234567; call.group = 1001;
    p2.calls = {call};
    single<P25p2Receiver>("p25", p2.rate, 0, looped(p25p2Signal(p2)));
    fineTuning();
    wide(10, "dmr");
    wide(39, "nxdn");
    throughEngine();
    printf(fails ? "FAILED %d\n" : "ok\n", fails);
    return fails ? 1 : 0;
}
