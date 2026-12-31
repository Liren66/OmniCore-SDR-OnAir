// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the measuring part: the keying family and symbol rate of synthetic signals, nothing digital in noise, a carrier,
// voice-like FM and AM, the timing of bursts, and the time it takes. ONAIR_TEST_LONG=1: 20 seeds a case and 50 of each non-digital signal,
// also at Es/N0 10 dB (printed, not judged).
#include "dect2/sigreader/sigreader_measure.h"
#include "dect2/sigreader/sigreader_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_long.h"
#include "../common/test_util.h"
namespace srgen = dect2::sigreader::gen;
using namespace srgen;
using namespace dect2::sigreader;

static const Family kWant[KindCount] = {Family::Fsk2, Family::Fsk2, Family::Fsk4, Family::Ook, Family::Bpsk, Family::Qpsk, Family::Psk8};

// ONAIR_SIGREADER_SEED=<n>: other signals than the ones the thresholds were set with
static const unsigned gSeed = getenv("ONAIR_SIGREADER_SEED") ? (unsigned)atoi(getenv("ONAIR_SIGREADER_SEED")) : 0;

static Measurement run(const std::vector<cf>& x, double fs, double centre, double width) {
    return measureSignal(reinterpret_cast<const dect2::cf32*>(x.data()), x.size(), fs, centre, width);
}
static double widthOf(const Mod& m) {
    if (m.kind == Fsk2 || m.kind == Gmsk) return m.shiftHz + m.rate;
    if (m.kind == Fsk4) return 3 * m.shiftHz + m.rate;
    return (m.kind == Ook ? 2.0 : 1.3) * m.rate;
}
static Mod draw(int kind, double rate, std::mt19937& rng) {
    std::uniform_real_distribution<double> u(0, 1);
    Mod m;
    m.kind = kind; m.rate = rate; m.fs = std::max(8000.0, rate * (8 + 8 * u(rng)));
    m.cfoHz = (2 * u(rng) - 1) * 0.2 * rate;
    m.shiftHz = kind == Gmsk ? rate / 2 : kind == Fsk2 ? rate * (0.8 + u(rng)) : rate * (0.35 + 0.65 * u(rng));
    m.bt = kind == Gmsk ? 0.3 + 0.2 * u(rng) : 0.5 + 0.5 * u(rng);
    m.rolloff = 0.25 + 0.25 * u(rng);
    return m;
}

static void families(double esN0, bool judge) {
    const int seeds = testLongPick(2, 20);
    printf("Es/N0 %.0f dB: right family, rate within 0.1 %% (of %d)\n", esN0, seeds);
    int allFam = 0, allRate = 0;
    for (double rate : {300.0, 4800.0, 50000.0})
        for (int k = 0; k < KindCount; k++) {
            int fam = 0, sr = 0;
            double shiftErr = 0;
            for (int s = 0; s < seeds; s++) {
                std::mt19937 rng(gSeed + (unsigned)(1000 * k + s + (int)rate));
                const Mod m = draw(k, rate, rng);
                auto x = modulate(m, (size_t)(m.fs * std::min(2.0, std::max(0.25, 3000 / rate))), rng);
                addNoise(x, noisePower(m, esN0), rng);
                const auto r = run(x, m.fs, 0.3 * m.cfoHz, widthOf(m));
                if (r.family != kWant[k]) continue;
                fam++;
                sr += std::fabs(r.symbolRate / rate - 1) < 0.001;
                if (k == Fsk2 || k == Fsk4) shiftErr = std::max(shiftErr, std::fabs(r.shiftHz / m.shiftHz - 1));
                if (judge) CHECK(std::fabs(r.carrierHz - m.cfoHz) < 0.05 * rate, "%s %.0f: carrier %.1f for %.1f", kindName(k), rate, r.carrierHz, m.cfoHz);
            }
            printf("  %-5s %6.0f Bd: family %2d  rate %2d", kindName(k), rate, fam, sr);
            if (k == Fsk2 || k == Fsk4) printf("  shift within %.0f %%", 100 * shiftErr);
            printf("\n");
            allFam += fam; allRate += sr;
            if (judge && testLong()) CHECK(fam >= 18 && sr >= 18, "%s %.0f Bd: family %d, rate %d of %d", kindName(k), rate, fam, sr, seeds);
        }
    const int all = 3 * KindCount * seeds;
    printf("  all: family %d, rate %d of %d\n", allFam, allRate, all);
    if (judge) CHECK(allFam >= (all * 9 + 9) / 10 && allRate >= (all * 9 + 9) / 10, "family %d, rate %d of %d", allFam, allRate, all);
}

static void nothingDigital() {
    const int seeds = testLongPick(8, 50);
    const char* name[] = {"noise", "carrier", "FM voice", "AM voice"};
    for (int k = 0; k < 4; k++) {
        int bad = 0;
        for (int s = 0; s < seeds; s++) {
            std::mt19937 rng(gSeed + (unsigned)(77000 + 100 * k + s));
            std::uniform_real_distribution<double> u(0, 1);
            const double fs = 48000, cfo = (2 * u(rng) - 1) * 500;
            const size_t n = 48000;
            std::vector<cf> x(n, cf(0, 0));
            if (k == 1) for (size_t i = 0; i < n; i++) x[i] = cf((float)std::cos(2 * kPi * cfo * i / fs), (float)std::sin(2 * kPi * cfo * i / fs));
            if (k == 2) x = fmVoice(n, fs, 1500 + 2000 * u(rng), cfo, rng);
            if (k == 3) x = amVoice(n, fs, 0.5 + 0.45 * u(rng), cfo, rng);
            addNoise(x, k == 0 ? 1.0 : 0.02, rng);
            const auto r = run(x, fs, 0, k >= 2 ? 10000 : 4000);
            if (r.family != Family::Unknown) { bad++; printf("  %s seed %d called %s %.0f Bd\n", name[k], s, familyName(r.family), r.symbolRate); }
        }
        printf("%-8s: %d of %d called digital\n", name[k], bad, seeds);
        CHECK(bad == 0, "%s called digital %d times", name[k], bad);
    }
}

static void bursts() {
    const double rate = 4800, fs = 48000, start = 0.0613, len = 0.050, period = 0.120;
    for (int k : {(int)Fsk2, (int)Qpsk, (int)Fsk4})
        for (int s = 0; s < testLongPick(2, 10); s++) {
            std::mt19937 rng(gSeed + (unsigned)(88000 + 100 * k + s));
            Mod m = draw(k, rate, rng);
            m.fs = fs;
            auto x = modulate(m, (size_t)fs, rng);
            for (size_t i = 0; i < x.size(); i++) {
                const double t = i / fs - start;
                if (t < 0 || std::fmod(t, period) >= len) x[i] = cf(0, 0);
            }
            addNoise(x, noisePower(m, 15), rng);
            const auto r = run(x, fs, 0.3 * m.cfoHz, widthOf(m));
            const double es = (r.burstStartSec - start) * rate, el = (r.burstLengthSec - len) * rate, ep = 100 * (r.burstPeriodSec / period - 1);
            printf("bursts %-5s: %s, %d seen, start %+.2f symbols, length %+.2f symbols, period %+.3f %%\n", kindName(k), familyName(r.family), r.bursts, es, el, ep);
            CHECK(std::fabs(es) <= 2 && std::fabs(el) <= 2 && std::fabs(ep) <= 1, "%s burst timing %.2f %.2f %.3f", kindName(k), es, el, ep);
            CHECK(r.family == kWant[k], "%s in bursts read as %s", kindName(k), familyName(r.family));
        }
}

static void cost() {
    std::mt19937 rng(9);
    Mod m;
    m.kind = Qpsk; m.rate = 4800; m.fs = 2e6; m.cfoHz = 800;
    auto x = modulate(m, 4000000, rng);
    addNoise(x, noisePower(m, 15), rng);
    const double t0 = threadCpuSecs();
    const auto r = run(x, m.fs, 0, 7000);
    printf("2 s at 2 Msps: %.0f ms of CPU, %s %.2f Bd\n", 1000 * (threadCpuSecs() - t0), familyName(r.family), r.symbolRate);
    CHECK(r.family == Family::Qpsk && std::fabs(r.symbolRate / 4800 - 1) < 0.001, "at 2 Msps: %s %.2f", familyName(r.family), r.symbolRate);
}

int main() {
    families(15, true);
    if (testLong()) families(10, false);
    nothingDigital();
    bursts();
    cost();
    return testSummary("sigreader measure");
}
