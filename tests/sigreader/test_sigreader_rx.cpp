// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the live receiver: four kinds of signal in blocks of 5 to 100 ms, one signal after another, a short gap, nothing
// out of noise or FM voice, processor time and memory.
#include "dect2/common/stable_random.h"
#include "dect2/sigreader/sigreader_rx.h"
#include "dect2/sigreader/sigreader_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_long.h"
#include "../common/test_util.h"
using namespace dect2::sigreader;
namespace gen = dect2::sigreader::gen;
using gen::TestSignal;
using dect2::cf32;

static bool right(const Telemetry& t, int w) {
    const double rate = w == TestSignal::Teletype ? 50 : w == TestSignal::Packet ? 1200 : 4800;
    if (t.state != Telemetry::State::Reading || std::fabs(t.symbolRate / rate - 1) > 0.01) return false;
    if (t.family != (w == TestSignal::Frames ? Family::Qpsk : Family::Fsk2)) return false;
    switch (w) {
    case TestSignal::Teletype: return t.text.find("THE STATION SENDS ITS REPORT") != std::string::npos && t.codeName.find("ITA2") == 0 && std::fabs(t.shiftHz / 170 - 1) < 0.1;
    case TestSignal::Packet: return !t.frames.empty();
    case TestSignal::Frames: return t.frameBits == 256;
    default: return std::fabs(t.burstLengthSec - 0.050) < 0.003 && std::fabs(t.burstPeriodSec - 0.120) < 0.002;
    }
}

struct Run {
    SigReaderRx rx;
    Telemetry t;
    std::mt19937 rng;
    double fs;
    Run(double fs_, double centre, double width, unsigned seed) : rng(seed), fs(fs_) { rx.configure(fs); rx.setBand(centre, width); }
    // blocks of 5 to 100 ms; true as soon as ok(t)
    template <class Source, class Ok> bool until(double seconds, Source source, Ok ok) {
        dect2::uniform_real_distribution<double> u(0.005, 0.1);
        std::vector<cf32> x;
        for (double done = 0; done < seconds;) {
            const double len = std::min(u(rng), seconds - done);
            x.resize((size_t)(len * fs) + 1);
            source(x.data(), x.size());
            rx.push(x.data(), x.size());
            done += (double)x.size() / fs;
            if (rx.telemetry(t, t.seq) && ok(t)) return true;
        }
        return false;
    }
};

static const double kFs[TestSignal::WhichCount] = {8000, 19200, 48000, 48000};
static double widthFor(int w) { return TestSignal((TestSignal::Which)w, 48000).widthHz(); }

static void kinds() {
    const int seeds = testLongPick(10, 40);
    for (int w = 0; w < TestSignal::WhichCount; w++) {
        int ok = 0;
        double took = 0;
        for (int s = 0; s < seeds; s++) {
            const double off = 13.0 * (s % 10) - 60;   // the teleprinter's band is 220 Hz wide
            TestSignal sig((TestSignal::Which)w, kFs[w], off, 15, 100u + (unsigned)s);
            Run r(kFs[w], 0, widthFor(w), (unsigned)(7 * s + w));
            const bool good = r.until(6.0, [&](cf32* x, size_t n) { sig.generate(x, n); }, [&](const Telemetry& t) { return right(t, w); });
            ok += good;
            if (good) took = std::max(took, r.t.timeSec);
            else printf("  seed %d: state %d %s %.1f Bd, text '%.30s', %zu frames, repeat %d\n", s, (int)r.t.state, familyName(r.t.family),
                        r.t.symbolRate, r.t.text.c_str(), r.t.frames.size(), r.t.frameBits);
        }
        printf("%-22s right within 6 s: %d of %d (latest %.1f s)\n", TestSignal::name((TestSignal::Which)w), ok, seeds, took);
        CHECK(ok * 10 >= seeds * 9, "%s: %d of %d", TestSignal::name((TestSignal::Which)w), ok, seeds);
    }
}

// The user's width is much wider than the signal: its own band is found and read in, also off the centre and beside a weaker signal
static void wideWidth() {
    const double fs = 100000;
    struct Case { double width, off, second; } cases[] = {{12500, 0, 0}, {25000, 0, 0}, {12500, 4000, 0}, {12500, 0, 5400}, {25000, -4000, 5400}};
    const int seeds = testLongPick(10, 40);
    for (const Case& c : cases)
        for (int w = 0; w < TestSignal::WhichCount; w++)
            for (double snr : {25.0, 15.0}) {
                int ok = 0;
                double latest = 0;
                for (int s = 0; s < seeds; s++) {
                    TestSignal sig((TestSignal::Which)w, fs, c.off, snr, 50u + (unsigned)s);
                    TestSignal other(w == TestSignal::Teletype ? TestSignal::Packet : TestSignal::Teletype, fs, w == TestSignal::Teletype ? 4000 : c.second, 60, 90u + (unsigned)s);
                    std::vector<cf32> y;
                    Run r(fs, 0, c.width, (unsigned)(7 * s + w));
                    const double limit = (w == TestSignal::Teletype ? 4.7 : 2.4) + 2;   // the exact width's time and two seconds
                    const bool good = r.until(limit, [&](cf32* x, size_t n) {
                        sig.generate(x, n);
                        if (c.second == 0) return;
                        y.resize(n);
                        other.generate(y.data(), n);
                        for (size_t i = 0; i < n; i++) x[i] += 0.316f * y[i];   // 10 dB weaker
                    }, [&](const Telemetry& t) {
                        const double rate = sig.rate();
                        if (t.state != Telemetry::State::Reading || std::fabs(t.symbolRate / rate - 1) > 0.01 || std::fabs(t.carrierHz - c.off) > 0.1 * sig.widthHz()) return false;
                        return w == TestSignal::Teletype ? t.text.size() > 8 : right(t, w);
                    });
                    ok += good;
                    if (good) latest = std::max(latest, r.t.timeSec);
                    // a teleprinter's or a packet's band is much narrower than the user's; a wide one stays inside it
                    if (good) CHECK(r.t.bandWidthHz >= 0.6 * sig.widthHz() && r.t.bandWidthHz <= (w <= TestSignal::Packet ? 3.0 * sig.widthHz() : c.width) &&
                                    std::fabs(r.t.bandOffsetHz - c.off) <= (r.t.bandWidthHz < c.width ? 0.3 * sig.widthHz() : std::fabs(c.off)),
                                    "%s: band %.0f Hz wide at %.0f Hz", TestSignal::name((TestSignal::Which)w), r.t.bandWidthHz, r.t.bandOffsetHz);
                }
                printf("%-22s %2.0f dB, width %5.0f, at %5.0f Hz%s: %d of %d (latest %.1f s)\n", TestSignal::name((TestSignal::Which)w), snr, c.width, c.off,
                       c.second != 0 ? ", a second signal" : "", ok, seeds, latest);
                CHECK(ok * 10 >= seeds * 9, "%s at %.0f dB, width %.0f, offset %.0f: %d of %d", TestSignal::name((TestSignal::Which)w), snr, c.width, c.off, ok, seeds);
            }
}

// A weak teleprinter is known only after some seconds: its text must still begin with its first words, the samples are kept
static void firstWords(double width) {
    const double fs = 48000;
    int read = 0, whole = 0;
    for (int s = 0; s < 10; s++) {
        TestSignal sig(TestSignal::Teletype, fs, 13.0 * s - 60, 100, 100u + (unsigned)s);   // the noise added here: the same everywhere
        std::mt19937 rng(9u + (unsigned)s);
        dect2::normal_distribution<float> g(0.f, (float)std::sqrt(fs / 50 / std::pow(10.0, 1.3) / 2));   // Es/N0 13 dB
        Run r(fs, 0, width, (unsigned)s);
        bool text = false, begins = false;
        r.until(11, [&](cf32* x, size_t n) { sig.generate(x, n); for (size_t i = 0; i < n; i++) x[i] += cf32(g(rng), g(rng)); }, [&](const Telemetry& t) {
            text |= !t.text.empty();
            begins |= t.text.find("THE STATION SENDS") != std::string::npos;
            return false;
        });
        read += text; whole += begins;
    }
    printf("weak teleprinter, width %.0f: text in %d of 10, with its first words in %d\n", width, read, whole);
    CHECK(read >= (width > 1000 ? 3 : 5) && whole * 10 >= read * 8, "first words: %d of %d", whole, read);
}

static void changes() {
    const double fs = 48000;
    TestSignal a(TestSignal::Frames, fs, 0, 15, 5), b(TestSignal::Bursts, fs, 0, 15, 6);
    std::mt19937 rng(3);
    dect2::normal_distribution<float> g(0.f, (float)std::sqrt(10 / std::pow(10.0, 1.5) / 2));
    auto noise = [&](cf32* x, size_t n) { for (size_t i = 0; i < n; i++) x[i] = cf32(g(rng), g(rng)); };
    Run r(fs, 0, 9600, 11);
    auto from = [&](TestSignal& s) { return [&](cf32* x, size_t n) { s.generate(x, n); }; };
    auto never = [](const Telemetry&) { return false; };
    r.until(6, from(a), never);
    CHECK(right(r.t, TestSignal::Frames), "first signal: %s %.0f, repeat %d", familyName(r.t.family), r.t.symbolRate, r.t.frameBits);
    // 100 ms of nothing: the same reading goes on
    r.until(0.1, noise, never);
    size_t lost = 0;
    r.until(3, from(a), [&](const Telemetry& t) { lost += t.state != Telemetry::State::Reading || !t.list.empty(); return false; });
    CHECK(lost == 0, "a gap of 100 ms changed the reading (%zu looks)", lost);
    // it stops, another starts
    r.until(3, noise, never);
    CHECK(r.t.state == Telemetry::State::Listening && r.t.list.size() == 1 && r.t.list[0].frameBits == 256, "after it stopped: state %d, %zu in the list",
          (int)r.t.state, r.t.list.size());
    const double t0 = r.t.timeSec;
    const bool got = r.until(6, from(b), [](const Telemetry& t) { return right(t, TestSignal::Bursts); });
    printf("second signal right after %.1f s, %zu in the list\n", r.t.timeSec - t0, r.t.list.size());
    CHECK(got && r.t.list.size() == 1, "second signal not read: %s %.0f", familyName(r.t.family), r.t.symbolRate);
    // and one that follows straight on
    TestSignal c(TestSignal::Frames, fs, 0, 15, 8);
    const double t1 = r.t.timeSec;
    const bool on = r.until(6, from(c), [](const Telemetry& t) { return right(t, TestSignal::Frames); });
    printf("third signal, with no gap, right after %.1f s\n", r.t.timeSec - t1);
    CHECK(on && r.t.list.size() >= 2, "signal that followed with no gap not read: %s %.0f", familyName(r.t.family), r.t.symbolRate);
}

// A new signal right after the first was read: for a while the looks hold both, and a frame that repeats can look like four levels
static void early() {
    const double fs = 48000;
    TestSignal a(TestSignal::Bursts, fs, 0, 15, 200), b(TestSignal::Frames, fs, 0, 15, 300);
    Run r(fs, 0, 9600, 11);
    CHECK(r.until(6, [&](cf32* x, size_t n) { a.generate(x, n); }, [](const Telemetry& t) { return right(t, TestSignal::Bursts); }), "first signal not read");
    size_t wrong = 0;
    const bool got = r.until(6, [&](cf32* x, size_t n) { b.generate(x, n); }, [&](const Telemetry& t) {
        wrong += t.state == Telemetry::State::Reading && t.family != Family::Fsk2 && t.family != Family::Qpsk;
        return right(t, TestSignal::Frames);
    });
    CHECK(got && wrong == 0, "switch right after the first read: %s, %zu wrong looks", got ? "read" : "not read", wrong);
}

// Every time is signal time since configure, also after a new width or a reset: a list with packets from before and after stays in order
static void signalTimes() {
    TestSignal sig(TestSignal::Packet, 19200, 0, 20, 5);
    Run r(19200, 0, widthFor(TestSignal::Packet), 5);
    const auto source = [&](cf32* x, size_t n) { sig.generate(x, n); };
    double from = 0;
    for (int part = 0; part < 3; part++) {   // as configured, a new width, a reset
        if (part == 1) r.rx.setBand(0, 1.05 * widthFor(TestSignal::Packet));
        if (part == 2) r.rx.reset();
        const bool ok = r.until(12, source, [&](const Telemetry& t) { return t.timeSec > from + 6 && t.state == Telemetry::State::Reading && t.frames.size() >= 3; });
        CHECK(ok, "part %d: state %d, %zu frames", part, (int)r.t.state, r.t.frames.size());
        for (const FrameRead& f : r.t.frames) CHECK(f.timeSec >= from && f.timeSec <= r.t.timeSec, "part %d: a frame at %.1f s, read between %.1f and %.1f", part, f.timeSec, from, r.t.timeSec);
        from = r.t.timeSec;
    }
    // the signal that ends now is listed where the last part began
    r.until(4, [](cf32* x, size_t n) { std::fill(x, x + n, cf32(0, 0)); }, [](const Telemetry& t) { return !t.list.empty(); });
    CHECK(!r.t.list.empty() && r.t.list.back().timeSec > 10 && r.t.list.back().timeSec + r.t.list.back().lengthSec <= r.t.timeSec, "%zu listed, the last at %.1f s, now %.1f",
          r.t.list.size(), r.t.list.empty() ? 0.0 : r.t.list.back().timeSec, r.t.timeSec);
}

static void nothing() {
    const double fs = 48000, seconds[2] = {testLongPick(60.0, 600.0), testLongPick(60.0, 300.0)};
    for (int k = 0; k < 2; k++) {
        std::mt19937 rng(21u + (unsigned)k);
        dect2::normal_distribution<float> g(0.f, k ? 0.1f : 0.7f);
        Run r(fs, 0, 12500, 5);
        std::vector<gen::cf> v;
        size_t at = 0, claims = 0;
        r.until(seconds[k], [&](cf32* x, size_t n) {
            if (k && at + n > v.size()) { v = gen::fmVoice((size_t)(10 * fs), fs, 2500, 200, rng); at = 0; }
            for (size_t i = 0; i < n; i++) x[i] = cf32(g(rng), g(rng)) + (k ? cf32(v[at + i]) : cf32(0, 0));
            at += n;
        }, [&](const Telemetry& t) { claims += t.state == Telemetry::State::Reading || !t.text.empty() || !t.frames.empty() || !t.list.empty(); return false; });
        printf("%s, %.0f s: %zu claims\n", k ? "FM voice" : "noise", seconds[k], claims);
        CHECK(claims == 0, "%s: %zu claims", k ? "FM voice" : "noise", claims);
    }
}

// Processor time at 2 Msps, against the signal's own length; the yardstick is a chain of dependent products
static void cost() {
    const double fs = 2e6, sec = 8;
    double used[2];
    size_t mem = 0;
    for (int k = 0; k < 2; k++) {
        TestSignal sig(TestSignal::Frames, fs, 1000, 15, 9);
        std::vector<cf32> x((size_t)(0.5 * fs));   // made once: making it is not what is timed
        std::mt19937 rng(4);
        dect2::normal_distribution<float> g(0.f, 0.7f);
        if (k) sig.generate(x.data(), x.size()); else for (cf32& v : x) v = cf32(g(rng), g(rng));
        SigReaderRx rx;
        rx.configure(fs);
        rx.setBand(0, 25000);
        const double t0 = threadCpuSecs();
        for (int i = 0; i < (int)(sec / 0.5); i++)
            for (size_t o = 0; o < x.size(); o += 40000) rx.push(x.data() + o, std::min<size_t>(40000, x.size() - o));
        used[k] = (threadCpuSecs() - t0) / sec;
        mem = std::max(mem, rx.memoryBytes());
    }
    volatile float y = 1.f;
    float z = y;
    const double t0 = threadCpuSecs();
    for (int i = 0; i < 100000000; i++) z = z * 0.999999f + 1e-6f;
    y = z;
    const double chain = threadCpuSecs() - t0;
    printf("2 Msps, 25 kHz: noise %.1f %%, signal %.1f %% of a core (chain %.2f s), %.1f MB\n", 100 * used[0], 100 * used[1], chain, mem / 1e6);
    const double room = chain > 0.2 ? 5 * chain / 0.2 : 1;   // 10 % on the Mac this was made on
#ifdef __APPLE__
    const double limit = 0.10;
    (void)room;
#else
    const double limit = 0.10 * std::max(2.0, room);
#endif
    CHECK(used[0] < limit && used[1] < limit, "cost %.3f %.3f of a core", used[0], used[1]);
    CHECK(mem < 40u << 20, "memory %zu", mem);
}

int main() {
    const double t0 = threadCpuSecs();
    kinds();
    wideWidth();
    firstWords(widthFor(TestSignal::Teletype));
    firstWords(12500);
    changes();
    early();
    signalTimes();
    nothing();
    cost();
    printf("CPU %.1f s\n", threadCpuSecs() - t0);
    return testSummary("sigreader rx");
}
