// CMMB receiver on the test signal: the generator -> the real receiver -> the transport stream
// packets. This is the acceptance criterion of the mode: the numbered test packets come out of the
// receiver in order, with no gaps and none wrong.
#include "dect2/cmmb/cmmb_testkit.h"

#include <cmath>
#include <cstdio>
#include <cstring>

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
