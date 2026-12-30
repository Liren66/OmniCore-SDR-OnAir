// CMMB receiver on the test signal: the generator -> the real receiver -> the transport stream
// packets. This is the acceptance criterion of the mode: the numbered test packets come out of the
// receiver in order, with no gaps and none wrong.
#include "dect2/cmmb/cmmb_testkit.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

using namespace dect2;
using namespace dect2::cmmb;

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL line %d: %s  ", __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)

static const char* only = nullptr;
#define CASE(NAME) if (!only || strstr(NAME, only))

// The receiver found what was sent, and everything after the start-up came out right.
static void expectGood(const char* name, const kit::Result& r, double minFraction, double maxLockSec) {
    // the net rate of Annex E: 129.024 kbit a slot of 25 ms, 40 slots a frame
    const double perSec = 129.024 * 40.0 / 8.0 / 188.0;
    const double upTime = r.lastGoodSec - r.firstGoodSec;
    printf("  %-44s first packet at %.2f s, %llu good, %llu wrong, %llu missing; lock %s slot %d, C/N %.1f dB, MER %.1f dB, %.2f Mbps; cpu %.2fx real time\n",
           name, r.firstGoodSec, (unsigned long long)r.good, (unsigned long long)r.wrong, (unsigned long long)r.missing,
           r.tel.locked ? "yes" : "no", r.tel.slotNumber, r.tel.snrDb, r.tel.merDb, r.tel.netMbps,
           r.signalSec / std::max(r.rxCpu, 1e-9));
    CHECK(r.firstGoodSec >= 0 && r.firstGoodSec < maxLockSec, "%s: first packet at %.2f s", name, r.firstGoodSec);
    CHECK(r.wrong == 0, "%s: %llu wrong packets", name, (unsigned long long)r.wrong);
    CHECK(r.backwards == 0, "%s: the packets came out of order", name);
    CHECK(r.missing == 0, "%s: %llu packets missing", name, (unsigned long long)r.missing);
    CHECK((double)r.good >= minFraction * perSec * std::max(0.0, r.signalSec - maxLockSec), "%s: %llu packets, expected about %.0f",
          name, (unsigned long long)r.good, perSec * (r.signalSec - maxLockSec));
    CHECK(r.seqBack == 0, "%s: the telemetry sequence went back", name);
    CHECK(r.tel.locked, "%s: the receiver did not lock", name);
    CHECK(r.tel.slotNumber >= 0, "%s: no slot number", name);
    (void)upTime;
}

int main(int argc, char** argv) {
    if (argc > 1) { only = argv[1]; }

    // ---- the plain case: QPSK, rate 1/2, RS(240,224), 40 dB
    CASE("QPSK 40 dB") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 40);
        o.seconds = 2.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2 RS(240,224), 40 dB", r, 0.95, 0.6);
        CHECK(r.tel.merDb > 25.0 && r.tel.merDb < 42.0, "the MER %.1f dB at 40 dB, C/N %.1f dB", r.tel.merDb, r.tel.snrDb);
        CHECK(r.tel.modulation == 1 && r.tel.rate == 0 && r.tel.rsCode == 1, "the configuration in the telemetry");
        CHECK(r.tel.netMbps > 5.0 && r.tel.netMbps < 5.3, "the net rate %.3f Mbps", r.tel.netMbps);
        CHECK(r.tel.packets > 6000, "%llu packets", (unsigned long long)r.tel.packets);
    }

    // ---- a lower signal: the soft bits still decode
    CASE("QPSK 25 dB") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 25);
        o.seconds = 2.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2 RS(240,224), 25 dB", r, 0.95, 0.6);
        CHECK(r.tel.merDb > 18.0 && r.tel.merDb < 30.0, "the MER %.1f dB at 25 dB", r.tel.merDb);
    }
    CASE("QPSK 20 dB") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 20);
        o.seconds = 2.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2 RS(240,224), 20 dB", r, 0.9, 0.6);
    }

    // ---- an echo channel
    CASE("QPSK echo") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 30);
        o.sc.echoes.push_back({6.0, 60.0});
        o.seconds = 2.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2 RS(240,224), 30 dB, echo 6 dB at +60", r, 0.9, 0.6);
    }

    // ---- a carrier offset
    CASE("QPSK cfo") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 30);
        o.sc.cfoHz = 3000;
        o.seconds = 2.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2, 30 dB, cfo 3 kHz", r, 0.9, 0.8);
    }

    // ---- the offset the receiver reports is the one of the signal
    CASE("QPSK reported cfo") {
        for (double hz : {0.0, 20.0, -20.0, 150.0, -150.0, 300e3, -300e3}) {
            SignalConfig sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 20);
            sc.cfoHz = hz;
            std::vector<cf32> x((size_t)(0.2 * sc.rate));
            Signal(sc, testPacketSource(1)).generate(x.data(), x.size());
            CmmbReceiver rx;
            rx.configure(sc.rate, 8);
            rx.setConfig(sc.tx);
            rx.setDecoderThreads(0);
            rx.setLossless(true);
            rx.feed(x.data(), x.size());
            Telemetry t;
            rx.telemetry(t, 0);
            std::printf("   cfo %+.0f Hz: reported %+.2f Hz\n", hz, t.cfoHz);
            CHECK(std::fabs(t.cfoHz - hz) < 2.0, "offset %+.0f Hz reported as %+.2f Hz", hz, t.cfoHz);
        }
    }

    // ---- the sample clock of a cheap radio, with a carrier offset
    CASE("QPSK clock") {
        for (double ppm : {50.0, -50.0}) {
            kit::Scenario o;
            o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 25);
            o.sc.cfoHz = ppm * 40;
            o.clockPpm = ppm;
            o.seconds = 2.0;
            kit::Result r = kit::run(o);
            expectGood(ppm > 0 ? "QPSK 1/2, 25 dB, clock +50 ppm, cfo +2 kHz" : "QPSK 1/2, 25 dB, clock -50 ppm, cfo -2 kHz", r, 0.9, 0.8);
        }
    }

    // ---- the receiver starts just after a slot began, so the sync of that slot is whole and its start is missing
    CASE("QPSK start in a slot") {
        for (double ppm : {0.0, 50.0}) {
            kit::Scenario o;
            o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 25);
            o.startAt = 100;
            o.clockPpm = ppm;
            o.seconds = 2.0;
            kit::Result r = kit::run(o);
            expectGood(ppm > 0 ? "QPSK 1/2, 25 dB, starts 100 samples into a slot, clock +50 ppm" : "QPSK 1/2, 25 dB, starts 100 samples into a slot", r, 0.9, 0.8);
        }
    }

    // ---- odd chunk sizes and 8 bit samples
    CASE("QPSK odd chunks") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 30);
        o.chunkMode = 1;
        o.seconds = 2.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2, 30 dB, odd chunk sizes, 8 bit", r, 0.9, 0.8);
    }

    // ---- the lowest input rate: a slot is 200000 samples of it, fewer than the receiver takes at a time. Every slot that went in has come out
    // but for the last two (one is not whole, one is behind it), so what the receiver keeps does not grow.
    CASE("QPSK 8 Msps") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 25);
        o.sc.rate = 8e6;
        o.threads = 0;
        o.seconds = 3.0;
        kit::Result r = kit::run(o);
        expectGood("QPSK 1/2, 25 dB, 8 Msps", r, 0.95, 0.6);
        const int slots = (int)((r.tel.blocksOk + r.tel.blocksBad) / 30), sent = (int)std::lround(o.seconds / 0.025);
        CHECK(slots >= sent - 2, "8 Msps: %d slots went in, %d came out", sent, slots);
    }

    // ---- the signal goes: a fade of 0.9 s keeps the lock, 3 s without a signal end it, and it comes back with the signal
    CASE("lock and no signal") {
        for (int quiet = 0; quiet < 2; quiet++) {   // without a signal: noise as strong as the signal was, or nothing at all
            const SignalConfig sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 25);
            Signal sig(sc, testPacketSource(1));
            std::mt19937 rng(3);
            dect2::normal_distribution<float> nd(0.f, sc.rms / std::sqrt(2.f));
            CmmbReceiver rx;
            rx.configure(sc.rate, 8);
            rx.setConfig(sc.tx);
            rx.setDecoderThreads(0);
            rx.setLossless(true);
            Telemetry t;
            int without = 0;       // the reports without a lock of the last play()
            double endedAt = -1;   // the time of its first one
            const auto play = [&](double seconds, bool on) {
                without = 0; endedAt = -1;
                std::vector<cf32> x(20000);
                for (size_t at = 0; at < (size_t)(seconds * sc.rate); at += x.size()) {
                    if (on) sig.generate(x.data(), x.size());
                    else for (auto& v : x) { const float re = quiet ? 0.f : nd(rng), im = quiet ? 0.f : nd(rng); v = cf32(re, im); }
                    rx.feed(x.data(), x.size());
                    if (rx.telemetry(t, t.seq) && !t.locked && !without++) endedAt = (double)at / sc.rate;
                }
            };
            const char* name = quiet ? "nothing" : "noise";
            play(0.3, true);
            CHECK(t.locked && t.state == 2, "%s: no lock on the signal", name);
            play(0.9, false);
            CHECK(without == 0, "%s: the lock went after %.2f s", name, endedAt);
            play(0.3, true);
            CHECK(without == 0 && t.merDb > 20, "%s: %d reports without a lock after the fade, MER %.1f dB", name, without, t.merDb);
            play(3.0, false);
            printf("  the signal goes, then %-8s the lock ends after %.2f s\n", quiet ? "nothing:" : "noise:", endedAt);
            CHECK(!t.locked && t.state == 0 && !t.dataValid, "%s: after 3 s locked %d, state %d, data valid %d", name, t.locked, t.state, t.dataValid);
            CHECK(!quiet || (t.slotNumber == -1 && t.merDb == 0 && t.cells.empty()), "%s: slot %d, MER %.1f dB, %zu cells are left", name, t.slotNumber, t.merDb, t.cells.size());
            play(0.3, true);
            CHECK(t.locked && t.state == 2, "%s: the lock does not come back", name);
            // a reset, another configuration, another rate: at once, before any sample
            for (int how = 0; how < 3; how++) {
                if (how == 0) rx.reset(); else if (how == 1) rx.setConfig(sc.tx); else rx.configure(sc.rate, 8);
                CHECK(rx.telemetry(t, t.seq), "the receiver does not report its new start (%d)", how);
                CHECK(!t.locked && t.state == 0 && t.blocksOk == 0 && t.packets == 0 && t.merDb == 0 && t.slotNumber == -1 && t.cells.empty(),
                      "after a new start (%d): locked %d, state %d, %llu blocks, MER %.1f dB, slot %d", how, t.locked, t.state, (unsigned long long)t.blocksOk, t.merDb, t.slotNumber);
                play(0.2, true);
                CHECK(t.locked, "no lock after a new start (%d)", how);
            }
        }
    }

    // ---- samples that are not finite numbers count as zero: a few of them do no harm, and a stretch of nothing else is no signal
    CASE("not a number") {
        const SignalConfig sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 25);
        Signal sig(sc, testPacketSource(1));
        std::vector<cf32> x((size_t)(1.0 * sc.rate));
        sig.generate(x.data(), x.size());
        const float bad[3] = {std::nanf(""), INFINITY, -INFINITY};
        for (size_t i = 60000, k = 0; i < x.size(); i += 70001, k++) x[i] = k & 1 ? cf32(bad[k % 3], 0.1f) : cf32(0.1f, bad[k % 3]);
        CmmbReceiver rx;
        rx.configure(sc.rate, 8);
        rx.setConfig(sc.tx);
        rx.setDecoderThreads(0);
        rx.setLossless(true);
        Telemetry t;
        rx.feed(x.data(), x.size());
        rx.flush();
        rx.telemetry(t, 0);
        printf("  %d samples that are no numbers: %llu codewords good, %llu bad\n", (int)(x.size() / 70001), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        CHECK(t.blocksBad == 0 && t.blocksOk >= 38 * 30, "%llu codewords good, %llu bad", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        rx.reset();
        std::fill(x.begin(), x.end(), cf32(bad[0], bad[0]));
        rx.feed(x.data(), x.size());
        rx.flush();
        rx.telemetry(t, 0);
        CHECK(!t.locked && t.blocksOk == 0, "nothing but NaN: locked %d, %llu codewords good", t.locked, (unsigned long long)t.blocksOk);
    }

    // ---- the configuration that was asked for is a copy: whole, and the same after the next setConfig(), also of another thread
    CASE("config") {
        CmmbReceiver rx;
        rx.setDecoderThreads(0);
        TxConfig a, b;
        a.mod = Modulation::Qpsk; a.rate = LdpcRate::Half; a.rs = RsCode::R224; a.scramblerOption = 1;
        b.mod = Modulation::Qam16; b.rate = LdpcRate::ThreeQuarters; b.rs = RsCode::R176; b.scramblerOption = 5;
        const auto same = [](const TxConfig& x, const TxConfig& y) { return x.mod == y.mod && x.rate == y.rate && x.rs == y.rs && x.scramblerOption == y.scramblerOption; };
        rx.setConfig(a);
        const TxConfig& got = rx.config();
        rx.setConfig(b);
        CHECK(same(got, a), "the configuration that was handed out changed with setConfig()");
        std::atomic<bool> stop{false};
        std::thread other([&] { for (int i = 0; i < 200; i++) rx.setConfig(i & 1 ? a : b); stop = true; });
        long mixed = 0;
        while (!stop) { const TxConfig c = rx.config(); mixed += !same(c, a) && !same(c, b); }
        other.join();
        CHECK(mixed == 0, "%ld configurations were half of one and half of the other", mixed);
    }

    // ---- no signal: nothing comes out and the receiver stays unlocked
    CASE("noise only") {
        kit::Scenario o;
        o.sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, -80);
        o.seconds = 0.5;
        kit::Result r = kit::run(o);
        printf("  %-44s %llu good, %llu wrong, state %d\n", "noise only", (unsigned long long)r.good,
               (unsigned long long)r.wrong, r.tel.state);
        CHECK(r.good == 0 && r.tel.state == 0, "noise only: %llu packets, state %d", (unsigned long long)r.good, r.tel.state);
    }

    printf(failures ? "cmmb_rx: %d FAILED\n" : "cmmb_rx: all passed\n", failures);
    return failures ? 1 : 0;
}
