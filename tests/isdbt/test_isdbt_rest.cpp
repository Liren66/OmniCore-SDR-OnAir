// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The ISDB-T receiver rests while there is no signal: noise costs a small part of what a signal does, a signal that begins between two looks loses
// nothing, the caller's block size changes nothing, and flush() hands over what is left at the end of a recording.
#include "dect2/dsp/exact_resampler.h"
#include "dect2/isdbt/isdbt_gen.h"
#include "dect2/isdbt/isdbt_rx.h"
#include "../common/cpu_time.h"
#include "../common/impair.h"
#include "../common/test_env.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::isdbt;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)
static constexpr double kRate = 8e6;

static std::vector<cf32> signalAt(int mode, int guard, int nFrames, Params& p) {
    p = Params(); p.mode = mode; p.guard = guard;
    p.layer[0].segments = 13; p.layer[0].mod = k16Qam; p.layer[0].rate = kR12; p.layer[0].ti = 0;
    Generator gen(p, countingSource(5), 1);
    std::vector<cf32> sig, f, y;
    for (int i = 0; i < nFrames; i++) { gen.nextFrame(f); sig.insert(sig.end(), f.begin(), f.end()); }
    ExactResampler rs;
    rs.configure(kSampleRate, kRate);
    rs.process(sig.data(), sig.size(), y);
    return y;
}
static std::vector<cf32> lead(double seconds, const std::vector<cf32>& s, double snrDb) {
    std::vector<cf32> x((size_t)(seconds * kRate), cf32(0, 0));
    x.insert(x.end(), s.begin(), s.end());
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, 1.f);
    const float a = (float)std::sqrt(std::pow(10.0, -snrDb / 10) / 2);
    for (auto& v : x) v += cf32(g(rng) * a, g(rng) * a);
    return x;
}
template <class R> static void flushIt(R& r) { if constexpr (requires { r.flush(); }) r.flush(); }

struct Result { long good = 0, bad = 0; double lock = -1; int detect = 0; };
static Result receive(const std::vector<cf32>& x, size_t block) {
    IsdbtReceiver rx;
    rx.configure(kRate);
    Result r;
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        for (size_t i = 0; i < n; i++) { if (!(p[i * 188 + 1] & 0x80) && checkCountingPacket(p + i * 188)) r.good++; else r.bad++; }
    });
    for (size_t i = 0; i < x.size(); i += block) {
        rx.feed(x.data() + i, std::min(block, x.size() - i));
        if (r.lock < 0 && rx.detectLevel() >= 2) r.lock = (double)(i + block) / kRate;
    }
    flushIt(rx);
    r.detect = rx.detectLevel();
    return r;
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    Params p;
    const auto sig = signalAt(1, kGi16, 14, p);          // 0.77 s
    const double sigSecs = (double)sig.size() / kRate;

    // noise, and noise with a steady carrier
    {
        const auto x = lead(3.0, {}, 0);
        auto y = x;
        for (size_t i = 0; i < y.size(); i++) y[i] += std::polar(3.f, (float)(2 * M_PI * std::fmod(0.0371 * (double)i, 1.0)));
        const auto s = lead(0, sig, 25);
        double t = processCpuSecs();
        const Result a = receive(x, 65536);
        const double noise = (processCpuSecs() - t) / 3.0;
        t = processCpuSecs();
        const Result c = receive(s, 65536);
        const double with = (processCpuSecs() - t) / sigSecs;
        printf("  noise %.3f of a core, signal %.3f\n", noise, with);
        CHECK(a.detect == 0, "nothing is seen in noise");
        CHECK(c.good > 0 && c.bad == 0, "the strong signal decodes");
        CHECK(noise < 0.2 * with, "noise costs less than a fifth of what a signal does");
        CHECK(receive(y, 65536).detect == 0, "nothing is seen in a steady carrier");
    }
    // a start anywhere between two looks (64 ms apart) loses nothing: the lock comes as long after the start as without a lead
    {
        const Result ref = receive(lead(0, sig, 12), 4096);
        for (double at : {0.011, 0.037, 0.059, 0.083}) {
            const Result r = receive(lead(at, sig, 12), 4096);
            printf("  start %.3f s: lock %.3f s after it, %ld packets (%ld without a lead)\n", at, r.lock - at, r.good, ref.good);
            CHECK(r.lock > 0 && r.lock - at < ref.lock + 0.03, "lock after a start between two looks");
            CHECK(r.good >= ref.good - packetsPerFrame(p.mode, p.layer[0]), "packets after a start between two looks");
        }
    }
    // blocks of any size, near the threshold too; bad samples before the signal
    {
        auto x = lead(0.21, sig, 7.5);
        for (size_t i = 0; i < 400000; i += 3) x[i] = cf32(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
        const Result a = receive(x, 1), b = receive(x, 4096), c = receive(x, x.size());
        printf("  blocks of 1, 4096, all: %ld+%ld, %ld+%ld, %ld+%ld packets\n", a.good, a.bad, b.good, b.bad, c.good, c.bad);
        CHECK(a.good > 0 && a.good == b.good && b.good == c.good && a.bad == b.bad && b.bad == c.bad, "the block size changes nothing");
    }
    // flush() returns while another thread feeds and a third resets
    {
        IsdbtReceiver rx;
        rx.configure(kRate);
        std::atomic<bool> stop{false};
        std::thread feeder([&] { while (!stop) rx.feed(sig.data(), sig.size()); });
        RxTelemetry t;
        for (int i = 0; i < 20; i++) { flushIt(rx); rx.telemetry(t, 0); if (i % 5 == 4) rx.reset(); }
        stop = true;
        feeder.join();
        rx.reset();
        CHECK(!rx.telemetry(t, 0) && rx.detectLevel() == 0, "nothing is shown after a reset");
    }
    // ISDB-TSB: noise in front of the signal starts no long searches, whatever the size of the blocks
    for (int mode : {1, 3}) {
        constexpr double kNarrow = 2e6;
        Params q; q.mode = mode; q.guard = mode == 1 ? kGi16 : kGi8; q.tsb = 1;
        q.layer[0].segments = 1; q.layer[0].mod = kQpsk; q.layer[0].rate = kR12;
        Generator gen(q, countingSource(5), 1);
        std::vector<cf32> s, f, y;
        while ((double)s.size() < (mode == 1 ? 0.5 : 1.3) * kSampleRate / tsbDecimation(1)) { gen.nextFrame(f); s.insert(s.end(), f.begin(), f.end()); }
        ExactResampler rs;
        rs.configure(kSampleRate / tsbDecimation(1), kNarrow);
        rs.process(s.data(), s.size(), y);
        long least = 1 << 30, uneven = 0;
        for (int start = 0; start < 6; start++) {
            const size_t at = (size_t)((0.13 + 0.063 * start) * kNarrow);
            auto x = std::vector<cf32>(at, cf32(0, 0));
            x.insert(x.end(), y.begin(), y.end());
            double power = 0;
            for (const cf32& v : y) power += std::norm(v);
            const float a = (float)std::sqrt(power / (double)y.size() / std::pow(10.0, 1.2) / 2);
            std::mt19937 rng((unsigned)start + 70);
            dect2::normal_distribution<float> g(0.f, 1.f);
            for (auto& v : x) v += cf32(g(rng) * a, g(rng) * a);
            long got[2] = {0, 0};
            for (int b = 0; b < 2; b++) {
                const size_t block = b ? 65536 : 2048;
                IsdbtReceiver rx;
                rx.configureTsb(kNarrow, 6, 0);
                rx.setPacketCallback([&](const uint8_t* k, size_t n, double) { for (size_t i = 0; i < n; i++) got[b] += !(k[i * 188 + 1] & 0x80) && checkCountingPacket(k + i * 188); });
                for (size_t i = 0; i < x.size(); i += block) rx.feed(x.data() + i, std::min(block, x.size() - i));
                flushIt(rx);
            }
            least = std::min(least, got[0]);
            uneven += got[0] != got[1];
        }
        printf("  ISDB-TSB mode %d after noise: at least %ld packets\n", mode, least);
        CHECK(least > 0, "ISDB-TSB locks after any length of noise");
        CHECK(uneven == 0, "the block size changes nothing for ISDB-TSB");
    }
    // a signal beside the middle of the input is found whenever it starts
    for (double at : {0.115, 2.0}) for (double off : {-300e3, 900e3}) {
        auto x = lead(at, sig, 10);
        impair::shift(x, off, kRate);
        const Result r = receive(x, 65536);
        printf("  %.0f kHz off, start %.3f s: %ld packets\n", off / 1e3, at, r.good);
        CHECK(r.good > 0, "a signal off the middle that starts after noise");
    }
    // a signal is found as fast at any moment, with I and Q swapped too: no guess at that runs while the receiver rests
    for (int mode : {1, 3}) {
        const auto s = signalAt(mode, kGi8, mode == 1 ? 14 : 7, p);
        const double ref = receive(lead(0, s, 12), 16384).lock;
        for (double at : {0.0, 2.8, 3.3, 5.9}) for (bool swapped : {false, true}) {
            auto x = lead(at, s, 12);
            if (swapped) impair::swapIq(x);
            const Result r = receive(x, 16384);
            printf("  mode %d%s, start %.1f s: lock %.3f s after it, %ld packets\n", mode, swapped ? ", I and Q swapped" : "", at, r.lock - at, r.good);
            CHECK(r.lock > 0 && r.lock - at < ref + 0.1, "lock as fast at any start, I and Q swapped or not");
            CHECK(r.good > 0 && r.bad == 0, "packets at any start, I and Q swapped or not");
        }
    }
    // a signal whose guard interval shows but whose TMCC is too weak to read keeps no search busy, and is found when it gets stronger
    for (int mode : {1, 3}) {
        const auto s = signalAt(mode, kGi8, mode == 1 ? 60 : 15, p);
        const auto weak = lead(0, s, -5);
        double t = processCpuSecs();
        receive(lead(0, s, 25), 65536);
        const double readable = processCpuSecs() - t;
        t = processCpuSecs();
        const Result w = receive(weak, 65536);
        const double cost = processCpuSecs() - t;
        auto x = weak;
        const size_t rise = (size_t)(1.7 * kRate);
        const auto strong = lead(0, s, 15);
        std::copy(strong.begin() + (long)rise, strong.end(), x.begin() + (long)rise);
        const Result r = receive(x, 16384);
        printf("  mode %d at -5 dB: %.2f of the time of a readable signal; from there to 15 dB: lock %.2f s after the rise\n", mode, cost / readable, r.lock - 1.7);
        CHECK(w.good == 0 && w.bad == 0, "no packets out of a signal that is too weak");
        CHECK(cost < 0.5 * readable, "a signal too weak to read costs less than half of one that is read");
        CHECK(r.lock > 1.7 && r.lock < 1.7 + 1.5, "a signal that gets readable is found within 1.5 s");
    }
    // a signal that moves without a pause is found at its new place
    {
        auto x = signalAt(1, kGi8, 16, p), y = signalAt(1, kGi8, 45, p);
        const size_t first = x.size();
        impair::shift(x, 300e3, kRate);
        impair::shift(y, -300e3, kRate);
        x.insert(x.end(), y.begin(), y.end());
        x = lead(0, x, 15);
        const Result a = receive(std::vector<cf32>(x.begin(), x.begin() + (long)first), 16384), b = receive(x, 16384);
        printf("  from +300 to -300 kHz: %ld packets, %ld of them after the move\n", b.good, b.good - a.good);
        CHECK(a.good > 0 && b.good > a.good + a.good / 2, "a signal that moves without a pause");
    }
    // ISDB-TSB with I and Q swapped: the TMCC carriers of one segment in mode 2 fit both ways round, 15 carriers apart; the pilots tell. A
    // three-segment signal that was away for 7 s comes back with three segments.
    {
        constexpr double kNarrow = 2.048e6;
        auto narrow = [&](int segments, int mode, double seconds) {
            Params q; q.mode = mode; q.guard = kGi8; q.tsb = segments;
            q.layer[0] = {1, kQpsk, kR12, 0};
            if (segments == 3) { q.partial = true; q.layer[1] = {2, k16Qam, kR12, 0}; }
            const double native = kSampleRate / tsbDecimation(segments);
            Generator gen(q, countingSource(5), 1);
            std::vector<cf32> s, f, y;
            while ((double)s.size() < seconds * native) { gen.nextFrame(f); s.insert(s.end(), f.begin(), f.end()); }
            ExactResampler rs;
            rs.configure(native, kNarrow);
            rs.process(s.data(), s.size(), y);
            double power = 0;
            for (const cf32& v : y) power += std::norm(v);
            const float a = (float)std::sqrt((double)y.size() / power);
            for (cf32& v : y) v *= a;
            return y;
        };
        auto run = [&](const std::vector<cf32>& x, int& segments) {
            IsdbtReceiver rx;
            rx.configureTsb(kNarrow, 6, 0);
            Result r;
            rx.setPacketCallback([&](const uint8_t* k, size_t n, double) { for (size_t i = 0; i < n; i++) (!(k[i * 188 + 1] & 0x80) && checkCountingPacket(k + i * 188) ? r.good : r.bad)++; });
            for (size_t i = 0; i < x.size(); i += 16384) rx.feed(x.data() + i, std::min<size_t>(16384, x.size() - i));
            flushIt(rx);
            segments = rx.tsbSegments();
            return r;
        };
        for (int segments : {1, 3}) for (int mode : {2, 3}) {
            auto x = lead(0, narrow(segments, mode, segments == 3 ? 2.2 : 1.6), 20);
            int got = 0;
            const Result a = run(x, got);
            impair::swapIq(x);
            const Result b = run(x, got);
            printf("  ISDB-TSB, %d segment(s), mode %d: %ld packets, I and Q swapped %ld and %ld bad\n", segments, mode, a.good, b.good, b.bad);
            CHECK(a.good > 0 && b.good >= a.good * 9 / 10 && b.bad == 0, "ISDB-TSB with I and Q swapped");
        }
        // three segments beside the centre, which one segment cannot read; and an offset of half a carrier, where the estimate of its fraction
        // jumps between +0.5 and -0.5 (mode 1: 1984 Hz)
        for (double hz : {-300e3, 300e3}) {
            auto x = narrow(3, 2, 2.2);
            impair::shift(x, hz, kNarrow);
            int got = 0;
            const Result a = run(lead(0, x, 20), got);
            printf("  three segments at %+.0f kHz: %d segments, %ld packets, %ld bad\n", hz / 1e3, got, a.good, a.bad);
            CHECK(got == 3 && a.good > 0 && a.bad == 0, "three segments beside the centre");
        }
        long centred = 0;
        for (double hz : {0.0, kSampleRate / 2048 / 2, -kSampleRate / 2048 / 2}) {
            auto x = narrow(1, 1, 0.9);
            impair::shift(x, hz, kNarrow);
            int got = 0;
            const Result a = run(lead(0, x, 14), got);
            if (hz == 0) centred = a.good;
            printf("  one segment, mode 1, %+.0f Hz: %ld packets, %ld bad\n", hz, a.good, a.bad);
            CHECK(a.good > 0 && a.good >= centred * 9 / 10 && a.bad == 0, "half a carrier off");
        }
        const auto s = narrow(3, 2, 2.0);
        auto x = s;
        x.resize(x.size() + (size_t)(7 * kNarrow), cf32(0, 0));
        x.insert(x.end(), s.begin(), s.end());
        int before = 0, after = 0;
        const Result a = run(lead(0, s, 20), before), b = run(lead(0, x, 20), after);
        printf("  three segments, 7 s away: %d and %d segments, %ld and %ld packets\n", before, after, a.good, b.good);
        CHECK(before == 3 && after == 3 && b.good > a.good + a.good / 2, "three segments again after a long fade");
        // the carriers of that ambiguity once more: the signal turns over and moves 15 carriers, and its TMCC reads on without a break
        auto y = narrow(1, 2, 1.6), z = narrow(1, 2, 5.0);
        impair::swapIq(z);
        impair::shift(z, -15 * kSampleRate / 4096, kNarrow);
        const Result c = run(lead(0, y, 20), before);
        y.insert(y.end(), z.begin(), z.end());
        const Result d = run(lead(0, y, 20), after);
        printf("  turned over under a TMCC that reads on: %ld packets before, %ld after\n", c.good, d.good - c.good);
        CHECK(d.good > 2 * c.good, "a signal that is read the wrong way round is searched again");
    }
    // reset() and configure() from the packet callback
    for (int how = 0; how < 2; how++) {
        const auto x = lead(0, sig, 20);
        IsdbtReceiver rx;
        rx.configure(kRate);
        int calls = 0, starts = 0;
        long after = 0;
        rx.setPacketCallback([&](const uint8_t*, size_t n, double) {
            after += (long)n;
            if (++calls != 5 || starts == 2) return;
            calls = 0; after = 0; starts++;
            if (how) rx.configure(kRate, 6); else rx.reset();
        });
        for (int k = 0; k < 3; k++) for (size_t i = 0; i < x.size(); i += 65536) rx.feed(x.data() + i, std::min<size_t>(65536, x.size() - i));
        rx.flush();
        printf("  %s in the callback: %d times, %ld packets after\n", how ? "configure" : "reset", starts, after);
        CHECK(starts == 2 && after > 0, "the receiver goes on after a start from its own callback");
    }
    // flush() itself hands over what the last symbols and the decoder thread still have, wherever the recording ends. How much that is depends on
    // how far the decoder thread is behind at that moment, which may be nothing at all. So the count to reach comes from a receiver without a
    // decoder thread, which has decoded everything when feed() returns.
    {
        const auto whole = lead(0, sig, 20);
        const char* const given = std::getenv("DECT2_ISDBT_THREADS");
        const std::string threads = given ? given : "";
        long before = 0;
        for (int cut = 0; cut < 8; cut++) {
            const std::vector<cf32> x(whole.begin(), whole.begin() + (long)(2600000 + 6007 * cut));
            long none = 0, got = 0;
            {
                testSetEnv("DECT2_ISDBT_THREADS", "0");
                IsdbtReceiver rx;
                rx.configure(kRate);
                rx.setPacketCallback([&](const uint8_t*, size_t n, double) { none += (long)n; });
                rx.feed(x.data(), x.size());
                testSetEnv("DECT2_ISDBT_THREADS", threads.c_str());
            }
            IsdbtReceiver rx;
            rx.configure(kRate);
            rx.setPacketCallback([&](const uint8_t*, size_t n, double) { got += (long)n; });
            rx.feed(x.data(), x.size());
            before += got;
            rx.flush();
            const long all = got;
            rx.flush();
            const Result r = receive(x, 4096);
            printf("  flush, end %d: %ld packets, at least %ld\n", cut, all, none);
            CHECK(none > 0 && all >= none && all == r.good + r.bad, "flush() delivers what is left");
            CHECK(got == all, "a second flush() has nothing more");
        }
        printf("  before the flush: %ld packets\n", before);
    }
    printf(fails ? "isdbt rest: FAILED\n" : "isdbt rest: ok\n");
    return fails ? 1 : 0;
}
