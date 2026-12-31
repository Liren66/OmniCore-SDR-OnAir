// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the demodulator: bit errors against theory, carrier and clock errors, a gap, fading, the whole chain from samples to
// text, HDLC frames and a repeating frame, and nothing out of noise.
#include "dect2/sigreader/sigreader_demod.h"
#include "dect2/common/crc.h"
#include "dect2/sigreader/sigreader_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_long.h"
#include "../common/test_util.h"
namespace srgen = dect2::sigreader::gen;
using namespace srgen;
using namespace dect2::sigreader;

static const Family kWant[KindCount] = {Family::Fsk2, Family::Fsk2, Family::Fsk4, Family::Ook, Family::Bpsk, Family::Qpsk, Family::Psk8};
static const int kBits[KindCount] = {1, 1, 2, 1, 1, 2, 3};
// which bits the first stream gives for each symbol sent
static const int kLabel[KindCount][8] = {{0, 1}, {0, 1}, {0, 1, 2, 3}, {0, 1}, {1, 0}, {3, 1, 0, 2}, {0, 1, 3, 2, 6, 7, 5, 4}};

static const dect2::cf32* c32(const std::vector<cf>& x) { return reinterpret_cast<const dect2::cf32*>(x.data()); }
static double widthOf(const Mod& m) {
    if (m.kind == Fsk2 || m.kind == Gmsk) return m.shiftHz + m.rate;
    if (m.kind == Fsk4) return 3 * m.shiftHz + m.rate;
    return (m.kind == Ook ? 2.0 : 1.3) * m.rate;
}

// bit error rate theory allows at Es/N0 = g: matched filters, for the frequency and on-off keyings the noncoherent ones
static double theory(int kind, double db) {
    const double g = std::pow(10.0, db / 10);
    auto q = [](double x) { return 0.5 * std::erfc(x / std::sqrt(2.0)); };
    switch (kind) {
    case Bpsk: return q(std::sqrt(2 * g));
    case Qpsk: return q(std::sqrt(g));
    case Psk8: return 2.0 / 3 * q(std::sqrt(2 * g) * std::sin(kPi / 8));
    case Fsk4: return 1.0 * std::exp(-g / 2);
    default: return 0.5 * std::exp(-g / 2);
    }
}
// errors that are still within 1.5 dB of theory at db, over n bits
static size_t allowed(int kind, double db, size_t n) {
    const double e = theory(kind, db - 1.5) * (double)n;
    return (size_t)(e + 3 * std::sqrt(e) + 1);
}

struct Count { size_t err = 0, bits = 0, symbols = 0; };
// bit errors of the first stream against what was sent, symbols lined up by their times; only symbols after `from` seconds
static Count count(const Demodulated& d, const Sent& s, int kind, double trueRate, double from = 0) {
    Count c;
    const int M = 1 << kBits[kind], nb = kBits[kind];
    for (const Burst& b : d.bursts) {
        if (b.streams.empty()) continue;
        Count best;
        best.err = (size_t)-1;
        const bool psk = kind >= Bpsk;
        for (int turn = 0; turn < (psk ? M : 1); turn++) {   // the carrier's phase can sit on any of the M places
            Count t;
            for (size_t i = 0; i < b.time.size(); i++) {
                if (b.time[i] < from) continue;
                const long k = std::lround(b.time[i] * trueRate + s.offset);
                if (k < 0 || k >= (long)s.sym.size()) continue;
                const int want = kLabel[kind][(s.sym[(size_t)k] + turn) % M];
                for (int bit = 0; bit < nb; bit++) t.err += b.streams[0].bits[i * (size_t)nb + (size_t)bit] != ((want >> (nb - 1 - bit)) & 1);
                t.bits += (size_t)nb;
                t.symbols++;
            }
            if (t.err < best.err) best = t;
        }
        c.err += best.err; c.bits += best.bits; c.symbols += best.symbols;
    }
    return c;
}

static Mod draw(int kind, double rate, std::mt19937& rng) {
    dect2::uniform_real_distribution<double> u(0, 1);
    Mod m;
    m.kind = kind; m.rate = rate; m.fs = std::max(8000.0, rate * (8 + 8 * u(rng)));
    m.cfoHz = (2 * u(rng) - 1) * 0.2 * rate;
    m.shiftHz = kind == Gmsk ? rate / 2 : kind == Fsk2 ? rate * (0.8 + u(rng)) : kind == Fsk4 ? rate * (1 + 0.1 * u(rng)) : 0;   // 4FSK: theory is for tones a symbol rate apart
    m.bt = 0.5 + 0.5 * u(rng);
    m.rolloff = 0.25 + 0.25 * u(rng);
    return m;
}
// what measureSignal would say, as far off as it usually is
static Measurement told(const Mod& m, std::mt19937& rng) {
    dect2::uniform_real_distribution<double> u(-1, 1);
    Measurement r;
    r.family = kWant[m.kind];
    r.symbolRate = m.rate * (1 + 2e-4 * u(rng));
    r.shiftHz = m.shiftHz * (1 + 0.04 * u(rng));
    r.carrierHz = m.cfoHz + 0.02 * m.rate * u(rng);
    return r;
}

static void errorRates() {
    printf("bit errors at Es/N0 15 dB (errors / bits, allowed)\n");
    for (int k = 0; k < KindCount; k++)
        for (double rate : {300.0, 4800.0, 50000.0}) {
            Count all;
            double evm = 0;
            size_t sent = 0;
            const int seeds = testLongPick(10, 40);
            for (int s = 0; s < seeds; s++) {
                std::mt19937 rng((unsigned)(2000 * k + s + (int)rate));
                const Mod m = draw(k, rate, rng);
                const size_t ns = 1000;
                Sent tx;
                auto x = modulate(m, (size_t)((double)ns * m.fs / m.rate), rng, &tx);
                addNoise(x, noisePower(m, 15), rng);
                const auto d = demodulate(c32(x), x.size(), m.fs, told(m, rng));
                const Count c = count(d, tx, k, rate);
                all.err += c.err; all.bits += c.bits; all.symbols += c.symbols; sent += ns;
                if (!d.bursts.empty()) evm += d.bursts[0].evm / seeds;
            }
            const size_t ok = allowed(k, 15, all.bits);
            printf("  %-5s %6.0f Bd: %5zu / %6zu (%zu)  EVM %.0f %%\n", kindName(k), rate, all.err, all.bits, ok, 100 * evm);
            CHECK(all.err <= ok, "%s %.0f Bd: %zu errors in %zu bits, %zu allowed", kindName(k), rate, all.err, all.bits, ok);
            CHECK(all.symbols + 4 * (size_t)seeds >= sent, "%s %.0f Bd: %zu of %zu symbols came out", kindName(k), rate, all.symbols, sent);
        }
}

enum Fault { CarrierOff, ClockOff, Gap, Fade, Faults };
static void faults() {
    const char* name[] = {"carrier 0.2 off", "clock 50 ppm", "gap 20 ms", "fade 10 dB"};
    printf("faults: errors / bits after it (allowed)\n");
    for (int f = 0; f < Faults; f++)
        for (double rate : {300.0, 4800.0, 50000.0}) {
            printf("  %-15s %6.0f Bd:", name[f], rate);
            for (int k = 0; k < KindCount; k++) {
                Count all;
                for (int s = 0; s < testLongPick(3, 12); s++) {
                    std::mt19937 rng((unsigned)(31000 + 1000 * f + 100 * k + s + (int)rate));
                    Mod m = draw(k, rate, rng);
                    Measurement r = told(m, rng);
                    if (f == CarrierOff) r.carrierHz = m.cfoHz + (s & 1 ? -0.2 : 0.2) * rate;
                    Mod tm = m;
                    if (f == ClockOff) tm.rate = rate * (1 + (s & 1 ? -5e-5 : 5e-5));
                    const size_t ns = f == ClockOff ? 6000 : 2000;
                    Sent tx;
                    auto x = modulate(tm, (size_t)((double)ns * m.fs / m.rate), rng, &tx);
                    const double gapAt = 0.4 * (double)x.size() / m.fs, gapEnd = gapAt + 0.020;
                    if (f == Gap) for (size_t i = (size_t)(gapAt * m.fs); i < (size_t)(gapEnd * m.fs); i++) x[i] = cf(0, 0);
                    // down to -10 dB and up again, twice over the capture; 25 dB at the top keeps 15 dB at the bottom
                    if (f == Fade) for (size_t i = 0; i < x.size(); i++) x[i] *= (float)std::pow(10.0, -0.25 * (1 - std::cos(4 * kPi * (double)i / (double)x.size())));
                    addNoise(x, noisePower(m, f == Fade ? 25 : 15), rng);
                    const auto d = demodulate(c32(x), x.size(), m.fs, r);
                    // 1000 symbols of silence are no fade: the burst ends there and another starts (on-off keying is silent anyway)
                    if (f == Gap && rate == 50000.0 && k != Ook) CHECK(d.bursts.size() == 2, "gap, %s seed %d: %zu bursts", kindName(k), s, d.bursts.size());
                    const double from = f == Gap ? gapEnd + 8 / rate : 0;
                    const Count c = count(d, tx, k, tm.rate, from);
                    all.err += c.err; all.bits += c.bits;
                    const double want = (double)x.size() / m.fs - from;
                    CHECK((double)c.symbols > want * rate - 60, "%s %s %.0f Bd seed %d: %zu symbols of %.0f", name[f], kindName(k), rate, s, c.symbols, want * rate);
                }
                const size_t ok = allowed(k, 15, all.bits);
                printf(" %s %zu/%zu", kindName(k), all.err, ok);
                CHECK(all.err <= ok, "%s %s %.0f Bd: %zu errors in %zu bits, %zu allowed", name[f], kindName(k), rate, all.err, all.bits, ok);
            }
            printf("\n");
        }
}

// ---- the whole chain ----

struct Read { std::vector<TextFound> texts; std::vector<HdlcFrame> frames; std::vector<Repeat> repeats; std::vector<Bits> streams; };
// every candidate stream through the bit layer
static Read readAll(const Demodulated& d) {
    Read r;
    size_t variants = 0;
    for (const Burst& b : d.bursts) variants = std::max(variants, b.streams.size());
    for (size_t v = 0; v < variants; v++) {
        BitReader br;
        Bits all;
        for (const Burst& b : d.bursts) if (v < b.streams.size()) { br.push(b.streams[v].bits.data(), b.streams[v].bits.size()); all.insert(all.end(), b.streams[v].bits.begin(), b.streams[v].bits.end()); }
        for (auto& t : br.texts()) r.texts.push_back(t);
        for (auto& f : br.frames()) r.frames.push_back(f);
        const Repeat q = findRepeat(all);
        if (q.length) r.repeats.push_back(q);
        r.streams.push_back(std::move(all));
    }
    return r;
}
static Read chain(const std::vector<cf>& x, double fs, double width, Family want, const char* what, int seed) {
    const Measurement m = measureSignal(c32(x), x.size(), fs, 0, width);
    if (m.family != want) printf("  %s seed %d: measured as %s\n", what, seed, familyName(m.family));
    return readAll(demodulate(c32(x), x.size(), fs, m));
}

static void teleprinter() {
    const char* text = "THE STATION SENDS ITS REPORT EVERY HOUR. WIND FROM THE NORTH WEST 15 KNOTS, SEA 2 METRES.";
    std::vector<int> bits(30, 1);
    for (uint32_t w : encodeWords(text, Alphabet::Ita2)) {
        bits.push_back(0);
        for (int i = 0; i < 5; i++) bits.push_back((int)(w >> i) & 1);
        bits.push_back(1);
    }
    bits.insert(bits.end(), 20, 1);
    int ok = 0;
    const int seeds = testLongPick(10, 50);
    for (int s = 0; s < seeds; s++) {
        std::mt19937 rng(41000u + (unsigned)s);
        Mod m;
        m.kind = Fsk2; m.rate = 50; m.fs = 8000; m.shiftHz = 170; m.cfoHz = 7.0 * (s % 10) - 30; m.bt = 1;
        auto x = modulate(m, (size_t)((double)bits.size() * m.fs / m.rate), rng, nullptr, &bits);
        addNoise(x, noisePower(m, 15), rng);
        const Read r = chain(x, m.fs, 220, Family::Fsk2, "ITA2", s);
        bool found = false;
        for (const auto& t : r.texts) found |= t.alphabet == Alphabet::Ita2 && t.text.find(text) != std::string::npos;
        ok += found;
    }
    printf("ITA2 text at 50 Bd: %d of %d\n", ok, seeds);
    CHECK(10 * ok >= 9 * seeds, "ITA2 %d of %d", ok, seeds);
}

static void packet(double rate, double shift, double fs) {
    int ok = 0;
    const int seeds = testLongPick(10, 50);
    for (int s = 0; s < seeds; s++) {
        std::mt19937 rng(42000u + (unsigned)(s + (int)rate));
        std::vector<int> bits;
        std::vector<std::vector<uint8_t>> frames;
        auto flag = [&] { for (int i : {0, 1, 1, 1, 1, 1, 1, 0}) bits.push_back(i); };
        for (int f = 0; f < 4; f++) {
            for (int i = 0; i < 12; i++) flag();
            std::vector<uint8_t> d(30 + rng() % 40);
            for (auto& v : d) v = (uint8_t)rng();
            frames.push_back(d);
            const uint16_t c = dect2::crc::crc16X25(d.data(), d.size());
            d.push_back((uint8_t)c); d.push_back((uint8_t)(c >> 8));
            int ones = 0;
            for (uint8_t v : d) for (int i = 0; i < 8; i++) {
                const int b = (v >> i) & 1;
                bits.push_back(b);
                ones = b ? ones + 1 : 0;
                if (ones == 5) { bits.push_back(0); ones = 0; }
            }
        }
        for (int i = 0; i < 12; i++) flag();
        int level = 0;
        for (int& b : bits) { if (!b) level ^= 1; b = level; }   // NRZI
        Mod m;
        m.kind = Fsk2; m.rate = rate; m.fs = fs; m.shiftHz = shift; m.cfoHz = 0.02 * rate * (s % 10 - 5); m.bt = 0.5;
        auto x = modulate(m, (size_t)((double)bits.size() * fs / rate), rng, nullptr, &bits);
        addNoise(x, noisePower(m, 15), rng);
        const Read r = chain(x, fs, shift + rate, Family::Fsk2, "HDLC", s);
        size_t got = 0;
        for (const auto& want : frames) for (const auto& f : r.frames) if (f.data == want) { got++; break; }
        ok += got == frames.size();
    }
    printf("HDLC at %.0f Bd: all 4 frames in %d of %d\n", rate, ok, seeds);
    CHECK(10 * ok >= 9 * seeds, "HDLC %.0f: %d of %d", rate, ok, seeds);
}

static void repeating() {
    int ok = 0;
    const int seeds = testLongPick(10, 50);
    for (int s = 0; s < seeds; s++) {
        std::mt19937 rng(43000u + (unsigned)s);
        Bits frame(256);
        for (auto& v : frame) v = rng() & 1;
        std::vector<int> sym(128);
        for (int i = 0; i < 128; i++) for (int r = 0; r < 4; r++) if (kLabel[Qpsk][r] == 2 * frame[(size_t)(2 * i)] + frame[(size_t)(2 * i + 1)]) sym[(size_t)i] = r;
        Mod m;
        m.kind = Qpsk; m.rate = 4800; m.fs = 48000; m.cfoHz = 150.0 * (s % 10) - 600;
        auto x = modulate(m, 48000, rng, nullptr, &sym);
        addNoise(x, noisePower(m, 15), rng);
        // seed 0 is one whose spectrum looks like four frequencies
        if (s == 0) CHECK(measureSignal(c32(x), x.size(), m.fs, 0, 6200).family == Family::Qpsk, "repeating QPSK frame not measured as QPSK");
        const Read r = chain(x, m.fs, 6200, Family::Qpsk, "repeat", s);
        bool length = false, same = false;
        for (const auto& q : r.repeats) length |= q.length == 256;
        for (const Bits& b : r.streams)   // some reading holds the frame itself, turned over or not
            for (size_t at = 0; at < 256 && b.size() > 1024; at++)
                for (int inv = 0; inv < 2; inv++) {
                    int err = 0;
                    for (size_t i = 0; i < 256 && err < 4; i++) err += (b[512 + i] ^ inv) != frame[(at + i) % 256];
                    same |= err < 4;
                }
        ok += length && same;
    }
    printf("repeating 256-bit frame in QPSK: %d of %d\n", ok, seeds);
    CHECK(10 * ok >= 9 * seeds, "repeat %d of %d", ok, seeds);
}

static void noise() {
    size_t claims = 0, measured = 0;
    const int seeds = testLongPick(30, 100);
    for (int s = 0; s < seeds; s++) {
        std::mt19937 rng(44000u + (unsigned)s);
        std::vector<cf> x(48000, cf(0, 0));
        addNoise(x, 1.0, rng);
        const Measurement m = measureSignal(c32(x), x.size(), 48000, 0, 6000);
        measured += m.family != Family::Unknown;
        CHECK(demodulate(c32(x), x.size(), 48000, m).bursts.empty() || m.family != Family::Unknown, "bits out of nothing");
        // and with a wrong verdict forced on it
        const int k = s % KindCount;
        Measurement f;
        f.family = kWant[k];
        f.symbolRate = k == Psk8 ? 2400 : 4800;
        f.shiftHz = 3000;
        const Read r = readAll(demodulate(c32(x), x.size(), 48000, f));
        claims += r.texts.size() + r.frames.size() + r.repeats.size();
        for (const auto& t : r.texts) printf("  seed %d: %s, %.0f: %.40s\n", s, t.how().c_str(), t.score, t.text.c_str());
    }
    printf("noise, %d seeds: %zu called digital, %zu texts, frames or repeats\n", seeds, measured, claims);
    CHECK(measured == 0 && claims == 0, "noise: %zu verdicts, %zu claims", measured, claims);
}

int main() {
    const double t0 = threadCpuSecs();
    errorRates();
    faults();
    teleprinter();
    packet(1200, 1000, 19200);
    packet(9600, 4800, 76800);
    repeating();
    noise();
    printf("CPU %.1f s\n", threadCpuSecs() - t0);
    return testSummary("sigreader demod");
}
