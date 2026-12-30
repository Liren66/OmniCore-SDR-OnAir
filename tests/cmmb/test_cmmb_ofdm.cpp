// CMMB (GY/T 220.1-2006): the transform, the carrier map, the soft demapper, the beacon search and the
// front end. The slot is built here (docs/cmmb-chain.md §1): the transmitter model of another agent is
// not needed to check the front end.
#include "dect2/cmmb/cmmb_defs.h"
#include "dect2/cmmb/cmmb_ofdm.h"
#include "../../core/src/cmmb/cmmb_slotinfo.h"
#include <cstdlib>
#include "dect2/dsp/resampler.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <complex>
#include <vector>

using namespace dect2;
using namespace dect2::cmmb;

namespace {

int g_fail = 0;
#define CHECK(cond, ...)                                              \
    do {                                                              \
        if (!(cond)) {                                                \
            g_fail++;                                                \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);               \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
        }                                                             \
    } while (0)

constexpr double kPi = 3.14159265358979323846;
constexpr int kSlot = 250000;

// A small deterministic generator (the same value every run).
struct Rng {
    uint32_t s = 12345;
    uint32_t next() { s = s * 1664525u + 1013904223u; return s >> 8; }
    float uni() { return (float)(next() % 1000000u) / 1000000.f; }
    float norm() {   // about [-1, 1]
        return (float)((int)(next() % 2000001u) - 1000000) / 1000000.f;
    }
};

// ---------------------------------------------------------------------------------------------------
// The slot of docs/cmmb-chain.md §1: every segment (the TxID, the sync and the 53 OFDM symbols) is put
// in its window (the cyclic prefix and the guard intervals), weighted with the window of (9) and added
// to the slot. Consecutive segments overlap by 24 samples.
void addSegment(std::vector<cf32>& slot, int at, const std::vector<cf32>& body, int T1) {
    const int T0 = (int)body.size();
    const int L = T0 + T1 + 48;
    std::vector<cf32> seg((size_t)L, cf32(0, 0));
    for (int i = 0; i < 24; i++) seg[(size_t)i] = body[(size_t)(T0 - T1 - 24 + i)];   // the leading guard interval
    for (int i = 0; i < T1; i++) seg[(size_t)(24 + i)] = body[(size_t)(T0 - T1 + i)];  // the cyclic prefix
    for (int i = 0; i < T0; i++) seg[(size_t)(24 + T1 + i)] = body[(size_t)i];          // the body
    for (int i = 0; i < 24; i++) seg[(size_t)(24 + T1 + T0 + i)] = body[(size_t)i];    // the trailing guard interval
    for (int t = 0; t < L; t++) {
        float w = 1.f;
        if (t <= 24) w = 0.5f * (1.f - (float)std::cos(kPi * t / 24.0));
        else if (t >= L - 24) w = 0.5f * (1.f - (float)std::cos(kPi * (L - t) / 24.0));
        seg[(size_t)t] *= w;
    }
    for (int t = 0; t < L; t++) slot[(size_t)(at + t)] += seg[(size_t)t];
}

// The inverse transform of a spectrum, by the definition (the test builds the small ones directly).
std::vector<cf32> idft(const std::vector<cf32>& X, int n) {
    std::vector<cf32> out((size_t)n, cf32(0, 0));
    for (int k = 0; k < n; k++)
        for (int t = 0; t < n; t++) {
            const double a = 2.0 * kPi * (double)k * (double)t / (double)n;
            out[(size_t)t] += X[(size_t)k] * cf32((float)std::cos(a), (float)std::sin(a));
        }
    for (auto& v : out) v /= (float)n;
    return out;
}

// The carriers of a slot before the scrambler: the scattered pilots carry 1+0j, the continuous pilots
// their BPSK value and the data carriers a QPSK symbol.
struct SlotData {
    std::vector<cf32> carriers;   // 53 * 3076, before the scrambler
    std::vector<uint8_t> txInfo;  // the 16 bits of the transmission indication information
};

SlotData makeCarriers() {
    const Geometry& g = geometry();
    SlotData d;
    d.carriers.assign((size_t)g.symbols * (size_t)g.validCarriers, cf32(0, 0));
    d.txInfo.assign(16, 0);
    const uint8_t bits[16] = {1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 0, 1, 1};
    for (int b = 0; b < 16; b++) d.txInfo[(size_t)b] = bits[b];
    const QamPoint* bpsk = constellation(Modulation::Bpsk);
    const QamPoint* qpsk = constellation(Modulation::Qpsk);
    Rng rng;
    for (int s = 0; s < g.symbols; s++) {
        cf32* car = &d.carriers[(size_t)s * (size_t)g.validCarriers];
        for (int i = 0; i < g.validCarriers; i++) {
            if (isScatteredPilot(s, i)) { car[i] = cf32(1.f, 0.f); continue; }
            int cp = -1;
            const std::vector<int>& cont = continuousPilotPositions();
            for (size_t k = 0; k < cont.size(); k++) if (cont[k] == i) { cp = (int)k; break; }
            if (cp >= 0) {
                uint8_t bit = 0;
                for (int b = 0; b < 16; b++) {
                    const std::vector<int>& tp = txInfoPilotPositions();
                    bool hit = false;
                    for (int k = 0; k < 4; k++) if (tp[(size_t)(b * 4 + k)] == i) hit = true;
                    if (hit) { bit = d.txInfo[(size_t)b]; break; }
                }
                car[i] = cf32(bpsk[bit].re, bpsk[bit].im);
                continue;
            }
            const int label = (int)(rng.next() % 4u);
            car[i] = cf32(qpsk[label].re, qpsk[label].im);
        }
    }
    return d;
}

// The slot at 10 MHz: the beacon and the 53 OFDM symbols.
std::vector<cf32> buildSlot(const SlotData& d, Fft& fft) {
    const Geometry& g = geometry();
    // The slot is 250000 samples, but the window of the last symbol ends 24 samples later: those 24
    // samples are the guard interval that overlaps the next slot. The buffer holds them, or the last
    // segment writes past its end and takes the heap with it.
    std::vector<cf32> slot((size_t)kSlot + 24, cf32(0, 0));
    // the TxID: the 256 point inverse transform of X_ID (4.3.2.1)
    {
        const std::vector<uint8_t>& bits = txIdSequence(0);
        std::vector<cf32> X((size_t)g.txidIdft, cf32(0, 0));
        for (int i = 1; i <= 95; i++) X[(size_t)i] = cf32(bits[(size_t)(i - 1)] ? -1.f : 1.f, 0.f);
        for (int i = 160; i <= 255; i++) X[(size_t)i] = cf32(bits[(size_t)(i - 65)] ? -1.f : 1.f, 0.f);
        addSegment(slot, 0, idft(X, g.txidIdft), g.txidCp);
    }
    // the sync: the 2048 point inverse transform of X_b, twice (4.3.2.2)
    {
        const std::vector<int8_t>& chips = syncSequence();
        std::vector<cf32> wave((size_t)g.syncIdft, cf32(0, 0));
        for (int i = 0; i < g.syncIdft; i++) wave[(size_t)i] = cf32((float)chips[(size_t)i], 0.f);
        const std::vector<cf32> w = idft(wave, g.syncIdft);
        std::vector<cf32> body((size_t)g.syncBody, cf32(0, 0));
        for (int i = 0; i < g.syncBody; i++) body[(size_t)i] = w[(size_t)(i % g.syncIdft)];
        addSegment(slot, 384, body, 0);
    }
    // the 53 OFDM symbols: the inverse transform of the scrambled carriers (5.7)
    {
        const std::vector<cf32>& pc = scramblerSequence(0);
        std::vector<cf32> Z((size_t)g.fft, cf32(0, 0));
        std::vector<cf32> body((size_t)g.fft, cf32(0, 0));
        for (int s = 0; s < g.symbols; s++) {
            std::fill(Z.begin(), Z.end(), cf32(0, 0));
            for (int i = 0; i < g.validCarriers; i++) {
                const cf32 x = d.carriers[(size_t)s * (size_t)g.validCarriers + (size_t)i];
                const cf32 y = x * pc[(size_t)s * (size_t)g.validCarriers + (size_t)i];
                Z[(size_t)carrierBin(i)] = y;
            }
            fft.inverse(Z.data(), body.data());
            addSegment(slot, g.firstSymbol + g.ofdmStep * s, body, g.ofdmCp);
        }
    }
    return slot;
}

// The same slot at another sample rate (the radio's rate is not the channel's).
std::vector<cf32> resampleTo(const std::vector<cf32>& in, double inRate, double outRate) {
    RationalResampler rs;
    if (!rs.configure(inRate, outRate, nullptr, 0.0)) return {};
    std::vector<cf32> out;
    rs.process(in.data(), in.size(), out);
    return out;
}

// The carrier offset and the timing offset of a slot.
void impair(std::vector<cf32>& x, double cfoHz, double rate, int timing) {
    const double w = 2.0 * kPi * cfoHz / rate;
    for (size_t i = 0; i < x.size(); i++) {
        const double ph = w * (double)(i + (long)timing);
        x[i] *= cf32((float)std::cos(ph), (float)std::sin(ph));
    }
}

} // namespace

int main() {
    const Geometry& g = geometry();

    // ---- the transform
    {
        Fft fft;
        std::vector<cf32> in((size_t)g.fft), out((size_t)g.fft), back((size_t)g.fft);
        Rng rng;
        for (auto& v : in) v = cf32(rng.norm(), rng.norm());
        fft.forward(in.data(), out.data());
        fft.inverse(out.data(), back.data());
        double worst = 0;
        for (int i = 0; i < g.fft; i++) worst = std::max(worst, (double)std::abs(back[(size_t)i] - in[(size_t)i]));
        CHECK(worst < 1e-4f, "the transform does not come back (worst %.3g)", worst);
        // a single carrier: the energy lands in its bin
        const int k = 1234;
        for (int i = 0; i < g.fft; i++) {
            const double ph = 2.0 * kPi * (double)k * (double)i / (double)g.fft;
            in[(size_t)i] = cf32((float)std::cos(ph), (float)std::sin(ph));
        }
        fft.forward(in.data(), out.data());
        double peak = 0;
        int peakBin = -1;
        for (int i = 0; i < g.fft; i++) {
            const double p = std::abs(out[(size_t)i]);
            if (p > peak) { peak = p; peakBin = i; }
        }
        CHECK(peakBin == k, "the tone landed in bin %d instead of %d", peakBin, k);
        CHECK(std::fabs(peak - (double)g.fft) < 1.0, "the tone has the wrong magnitude (%.3f)", peak);
        double other = 0;
        for (int i = 0; i < g.fft; i++) if (i != k) other = std::max(other, (double)std::abs(out[(size_t)i]));
        CHECK(other < 1e-2, "the tone spread over the other bins (%.3g)", other);
    }

    // ---- the carrier map (5.7, (19))
    {
        int used = 0;
        bool mapOk = true;
        for (int i = 0; i < g.validCarriers; i++) {
            const int b = carrierBin(i);
            if (b < 0 || validIndexOfBin(b) != i) mapOk = false;
            if (b >= 1 && b <= 1538) used++;
            else if (b >= 2558 && b <= 4095) used++;
        }
        CHECK(mapOk, "carrierBin and validIndexOfBin are not inverses");
        CHECK(used == g.validCarriers, "%d carriers land in the used bins", used);
        CHECK(validIndexOfBin(0) == -1, "bin 0 is not virtual");
        for (int b = 1539; b <= 2557; b++) CHECK(validIndexOfBin(b) == -1, "bin %d is not virtual", b);
        CHECK(carrierBin(-1) == -1 && carrierBin(g.validCarriers) == -1, "the range of carrierBin is not checked");
    }

    // ---- the soft demapper (5.4)
    {
        for (Modulation mod : {Modulation::Bpsk, Modulation::Qpsk, Modulation::Qam16}) {
            const int bits = bitsPerSymbol(mod);
            const int n = constellationSize(mod);
            const QamPoint* c = constellation(mod);
            std::vector<cf32> sym((size_t)n);
            for (int k = 0; k < n; k++) sym[(size_t)k] = cf32(c[k].re, c[k].im);
            std::vector<float> llr((size_t)n * (size_t)bits, 0.f);
            demodulate(mod, sym.data(), (size_t)n, 0.5f, llr.data());
            for (int k = 0; k < n; k++)
                for (int b = 0; b < bits; b++) {
                    const float v = llr[(size_t)k * (size_t)bits + (size_t)b];
                    const int bit = (k >> b) & 1;
                    CHECK(bit ? v < 0.f : v > 0.f, "%s: the sign of the llr of label %d bit %d is wrong (%g)",
                          mod == Modulation::Bpsk ? "BPSK" : mod == Modulation::Qpsk ? "QPSK" : "16QAM", k, b, v);
                }
            // with noise the magnitudes follow the distance and the noise variance
            Rng rng;
            const float nv = 0.25f;
            std::vector<cf32> noisy((size_t)n);
            for (int k = 0; k < n; k++) noisy[(size_t)k] = cf32(c[k].re + 0.5f * rng.norm(), c[k].im + 0.5f * rng.norm());
            demodulate(mod, noisy.data(), (size_t)n, nv, llr.data());
            double mean = 0;
            for (size_t i = 0; i < llr.size(); i++) mean += std::fabs(llr[i]);
            mean /= (double)llr.size();
            CHECK(mean > 0.5f, "%s: the llr magnitudes are too small (%g)", mod == Modulation::Bpsk ? "BPSK" :
                  mod == Modulation::Qpsk ? "QPSK" : "16QAM", mean);
        }
    }

    // ---- the soft demapper against the max-log rule as it is written: the nearest point with a 0 and the nearest one with a 1, out of all of them
    for (Modulation mod : {Modulation::Bpsk, Modulation::Qpsk, Modulation::Qam16}) {
        const int bits = bitsPerSymbol(mod), points = constellationSize(mod);
        const QamPoint* c = constellation(mod);
        const auto reference = [&](cf32 y, int b) {
            double d[2] = {1e300, 1e300};
            for (int k = 0; k < points; k++) {
                const double dr = (double)y.real() - c[k].re, di = (double)y.imag() - c[k].im;
                d[(k >> b) & 1] = std::min(d[(k >> b) & 1], dr * dr + di * di);
            }
            return d[1] - d[0];
        };
        Rng rng;
        const int n = 3001;
        std::vector<cf32> y((size_t)n);
        std::vector<float> llr((size_t)(n * bits));
        double worst = 0;
        for (float gain : {1e-6f, 1e-3f, 1.f, 37.f, 1e3f})
            for (float size : {0.1f, 1.5f, 40.f}) {
                for (auto& v : y) { const float re = rng.norm(), im = rng.norm(); v = cf32(size * re, size * im); }
                demodulate(mod, y.data(), (size_t)n, 1.f / gain, llr.data());
                for (int s = 0; s < n; s++)
                    for (int b = 0; b < bits; b++) {
                        const double want = reference(y[(size_t)s], b), got = (double)llr[(size_t)(s * bits + b)] / gain;
                        // relative to the soft bit, but not finer than a float tells the carrier itself
                        worst = std::max(worst, std::fabs(got - want) / std::max(std::fabs(want), 0.01 * (1.0 + (double)std::abs(y[(size_t)s]))));
                    }
            }
        CHECK(worst < 1e-4, "%d points: the soft bits are off by %.3g", points, worst);

        // what is not a carrier gives soft bits of 0, and a very strong one finite ones; its neighbours are not touched
        const float nan = std::nanf(""), inf = HUGE_VALF;
        const std::vector<cf32> bad = {{nan, 0.3f}, {0.3f, nan}, {nan, nan}, {inf, 0.3f}, {0.3f, -inf}, {inf, -inf}, {nan, inf}, {1e16f, 0.f}, {-3e38f, 3e38f}, {0.f, 2e19f}};
        const std::vector<cf32> strong = {{1e14f, -1e14f}, {-9e14f, 0.f}, {0.f, 0.f}, {1e-40f, -1e-40f}};
        for (float nv : {1.f, 1e-12f, 1e-30f, 0.f, inf}) {
            std::vector<cf32> in;
            for (cf32 v : bad) { in.push_back(v); in.push_back(cf32(0.5f, -0.2f)); }
            for (cf32 v : strong) in.push_back(v);
            std::vector<float> o(in.size() * (size_t)bits, nan), one((size_t)bits);
            demodulate(mod, in.data(), in.size(), nv, o.data());
            demodulate(mod, &in[1], 1, nv, one.data());
            for (size_t i = 0; i < o.size(); i++) CHECK(std::isfinite(o[i]), "%d points: the soft bit %zu is not finite (noise %g)", points, i, (double)nv);
            for (size_t i = 0; i < bad.size(); i++)
                for (size_t b = 0; b < (size_t)bits; b++) {
                    CHECK(o[2 * i * (size_t)bits + b] == 0.f, "%d points: the bad carrier %zu gives %g", points, i, (double)o[2 * i * (size_t)bits + b]);
                    CHECK(o[(2 * i + 1) * (size_t)bits + b] == one[b], "%d points: the neighbour of the bad carrier %zu changed", points, i);
                }
        }
    }

    // ---- the list of the data carriers (5.5.3) against the test of every carrier
    {
        std::vector<char> continuous((size_t)g.validCarriers, 0);
        for (int p : continuousPilotPositions()) continuous[(size_t)p] = 1;
        int p = 0, wrong = 0;
        for (int s = 0; s < g.symbols; s++)
            for (int i = 0; i < g.validCarriers; i++)
                if (!continuous[(size_t)i] && !isScatteredPilot(s, i)) wrong += dataCarriers().at(p++) != (size_t)(s * g.validCarriers + i);
        CHECK(p == g.dataPerSlot && wrong == 0, "%d data carriers, %d of them in the wrong place", p, wrong);
    }

    // ---- the slot and the beacon
    Fft fft;
    const SlotData data = makeCarriers();
    const std::vector<cf32> slot = buildSlot(data, fft);

    // ---- the body of symbol 0 as it sits in the slot (the slot builder against the geometry)
    {
        const std::vector<cf32>& pc = scramblerSequence(0);
        std::vector<cf32> work((size_t)g.fft), spec((size_t)g.fft);
        for (int i = 0; i < g.fft; i++) work[(size_t)i] = slot[(size_t)(5040 + i)];
        fft.forward(work.data(), spec.data());
        double worst = 0;
        for (int i = 0; i < g.validCarriers; i++) {
            const cf32 want = data.carriers[(size_t)i] * pc[(size_t)i];
            worst = std::max(worst, (double)std::abs(spec[(size_t)carrierBin(i)] - want));
        }
        CHECK(worst < 1e-3, "the body of symbol 0 does not match the carriers (worst %.3g)", worst);
    }

    // ---- the sync (4.3.2.2)
    {
        Sync sync;
        std::vector<int> symStart;
        int slotStart = -1;
        // the slot at the very beginning of the block
        CHECK(sync.find(slot.data(), slot.size(), 10e6, symStart, slotStart), "the sync was not found at the start");
        printf("  sync at the start: found=%d slotStart=%d sym0=%d\n", (int)(slotStart == 0), slotStart,
               symStart.empty() ? -1 : symStart[0]);
        const int timing = 1000;   // the slot does not start at the beginning of the block
        std::vector<cf32> block((size_t)(kSlot + timing + 500), cf32(0, 0));
        for (int i = 0; i < kSlot; i++) block[(size_t)(timing + i)] = slot[(size_t)i];
        const double cfo = 137500.0;
        impair(block, cfo, 10e6, 0);
        CHECK(sync.find(block.data(), block.size(), 10e6, symStart, slotStart), "the sync was not found");
        CHECK(slotStart == timing, "the slot starts at %d instead of %d", slotStart, timing);
        CHECK(symStart.size() == (size_t)g.symbols, "%d symbol starts instead of %d", (int)symStart.size(), g.symbols);
        bool startsOk = true;
        for (int n = 0; n < g.symbols; n++) if (symStart[(size_t)n] != timing + g.firstSymbol + g.ofdmStep * n) startsOk = false;
        CHECK(startsOk, "the symbol starts are wrong");
        // the carrier offset: the sync knows it only through its own correlation, so it is checked here
        // through the front end (which needs it) and by the position of the symbols.
        for (double c : {-91250.0, 137500.0, 250000.0}) {
            Sync s2;
            std::vector<cf32> b2 = block;
            impair(b2, c - cfo, 10e6, 0);
            std::vector<int> ss;
            int st = -1;
            CHECK(s2.find(b2.data(), b2.size(), 10e6, ss, st), "the sync was not found at %g Hz", c);
            CHECK(st == timing, "the slot starts at %d instead of %d (%g Hz)", st, timing, c);
        }
    }

    // ---- the front end: the channel rate, the rate of a radio and a carrier offset whose peak of the
    // beacon correlation falls on the left of the coarse point (the fine search has to correct it)
    for (int pass = 0; pass < 3; pass++) {
        const double rate = pass == 1 ? 12e6 : 10e6;
        const double cfo = pass == 0 ? 0.0 : (pass == 1 ? 88000.0 : 30000.0);
        std::vector<cf32> input;
        if (pass == 1) input = resampleTo(slot, 10e6, rate);
        else input = slot;
        CHECK(!input.empty(), "the resampling to %g Hz failed", rate);
        if (input.empty()) continue;
        impair(input, cfo, rate, 0);
        // a few samples more than the slot: the resampler of the radio rate does not land exactly on the
        // slot's end, and the front end only writes a slot it has completely
        input.resize(input.size() + 4000, cf32(0, 0));
        FrontEnd fe;
        fe.configure(rate);
        std::vector<cf32> carriers;
        std::vector<uint8_t> bits;
        fe.process(input.data(), input.size(), carriers, bits);
        CHECK(carriers.size() == (size_t)g.symbols * (size_t)g.validCarriers, "%g Hz: %d carriers instead of %d",
              rate, (int)carriers.size(), g.symbols * g.validCarriers);
        CHECK(bits.size() == 16, "%g Hz: %d information bits instead of 16", rate, (int)bits.size());
        if (carriers.size() != (size_t)g.symbols * (size_t)g.validCarriers) continue;
        // the scattered pilots carry 1+0j: their magnitude is one whatever the channel does to the phase.
        // A carrier offset that the front end does not remove turns up here and nowhere else: the pilots
        // are lone carriers, so a residual offset of a kilohertz already pulls them down.
        double worstPilot = 0;
        for (int s = 0; s < g.symbols; s++) {
            const cf32* car = &carriers[(size_t)s * (size_t)g.validCarriers];
            for (int i = 0; i < g.validCarriers; i++) {
                if (!isScatteredPilot(s, i)) continue;
                worstPilot = std::max(worstPilot, std::fabs(std::abs(car[(size_t)i]) - 1.0));
            }
        }
        CHECK(worstPilot < 0.15, "%g Hz: the scattered pilots are wrong (worst %.3g)", rate, worstPilot);
        if (pass == 0) {   // at the channel rate there is no resampling: the pilots are 1+0j
            double worst = 0;
            for (int s = 0; s < g.symbols; s++) {
                const cf32* car = &carriers[(size_t)s * (size_t)g.validCarriers];
                for (int i = 0; i < g.validCarriers; i++) {
                    if (!isScatteredPilot(s, i)) continue;
                    worst = std::max(worst, (double)std::abs(car[(size_t)i] - cf32(1.f, 0.f)));
                }
            }
            CHECK(worst < 0.02, "%g Hz: the scattered pilots are not 1+0j (worst %.3g)", rate, worst);
        }
        // the information bits
        int wrong = 0;
        for (int b = 0; b < 16; b++) if (bits[(size_t)b] != data.txInfo[(size_t)b]) wrong++;
        CHECK(wrong == 0, "%d of the 16 information bits are wrong", wrong);
        // the data carriers: the same as the ones that went in (up to the phase of the channel)
        double worst = 0;
        for (int s = 0; s < g.symbols; s++) {
            const cf32* car = &carriers[(size_t)s * (size_t)g.validCarriers];
            cf32 acc(0, 0);
            double energyWant = 0, energyGot = 0;
            for (int i = 0; i < g.validCarriers; i++) {
                if (isScatteredPilot(s, i)) continue;
                const cf32 want = data.carriers[(size_t)s * (size_t)g.validCarriers + (size_t)i];
                acc += car[(size_t)i] * std::conj(want);
                energyWant += (double)std::norm(want);
                energyGot += (double)std::norm(car[(size_t)i]);
            }
            const double coh = std::abs(acc) / std::sqrt(energyWant * energyGot);
            worst = std::max(worst, 1.0 - coh);
            // the resampling of the radio rate puts a fraction of a sample between the samples, which
            // rotates the carriers over the band: the coherence then stays a little below one
            if (std::getenv("CMMB_DBG")) std::printf("  [dbg] symbol %d at %g Hz: the coherence is %.4f\n", s, rate, coh);
            CHECK(coh > 0.85, "%g Hz: the carriers of symbol %d do not match (coherence %.3f)", rate, s, coh);
        }
        (void)worst;
    }

    // ---- multi-slot tracking fast path and relock after signal disruption + CFO shift
    {
        auto buildStream = [&](int nSlots, double cfoHz, size_t tailZeros) {
            std::vector<cf32> stream((size_t)(nSlots - 1) * (size_t)g.slotSamples + slot.size() + tailZeros, cf32(0, 0));
            for (int k = 0; k < nSlots; k++) {
                const size_t base = (size_t)k * (size_t)g.slotSamples;
                for (size_t i = 0; i < slot.size(); i++) stream[base + i] += slot[i];
            }
            impair(stream, cfoHz, 10e6, 0);
            return stream;
        };
        auto checkSlots = [&](const char* label, const std::vector<cf32>& carriers, const std::vector<uint8_t>& bits, int expectSlots) {
            const size_t perSlot = (size_t)g.symbols * (size_t)g.validCarriers;
            CHECK(carriers.size() == (size_t)expectSlots * perSlot, "%s: %d carriers instead of %d",
                  label, (int)carriers.size(), expectSlots * (int)perSlot);
            CHECK(bits.size() == (size_t)expectSlots * 16, "%s: %d information bits instead of %d",
                  label, (int)bits.size(), expectSlots * 16);
            if (carriers.size() != (size_t)expectSlots * perSlot || bits.size() != (size_t)expectSlots * 16) return;
            for (int k = 0; k < expectSlots; k++) {
                int wrong = 0;
                for (int b = 0; b < 16; b++) {
                    if (bits[(size_t)k * 16 + (size_t)b] != data.txInfo[(size_t)b]) wrong++;
                }
                CHECK(wrong == 0, "%s slot %d: %d of 16 information bits wrong", label, k, wrong);
                double worstPilot = 0;
                for (int s = 0; s < g.symbols; s++) {
                    const cf32* car = &carriers[(size_t)k * perSlot + (size_t)s * (size_t)g.validCarriers];
                    cf32 acc(0, 0);
                    double energyWant = 0, energyGot = 0;
                    for (int i = 0; i < g.validCarriers; i++) {
                        if (isScatteredPilot(s, i)) {
                            worstPilot = std::max(worstPilot, std::fabs(std::abs(car[(size_t)i]) - 1.0));
                        } else {
                            const cf32 want = data.carriers[(size_t)s * (size_t)g.validCarriers + (size_t)i];
                            acc += car[(size_t)i] * std::conj(want);
                            energyWant += (double)std::norm(want);
                            energyGot += (double)std::norm(car[(size_t)i]);
                        }
                    }
                    const double coh = std::abs(acc) / std::sqrt(energyWant * energyGot);
                    CHECK(coh > 0.85, "%s slot %d symbol %d: low coherence %.3f", label, k, s, coh);
                }
                CHECK(worstPilot < 0.15, "%s slot %d: scattered pilots off (worst %.3g)", label, k, worstPilot);
            }
        };
        auto feedChunked = [](FrontEnd& fe, const std::vector<cf32>& in, size_t chunk,
                              std::vector<cf32>& carriers, std::vector<uint8_t>& bits) {
            std::vector<cf32> outCarriers;
            std::vector<uint8_t> outBits;
            for (size_t pos = 0; pos < in.size(); pos += chunk) {
                const size_t n = std::min(chunk, in.size() - pos);
                fe.process(in.data() + pos, n, outCarriers, outBits);
                carriers.insert(carriers.end(), outCarriers.begin(), outCarriers.end());
                bits.insert(bits.end(), outBits.begin(), outBits.end());
            }
        };

        FrontEnd fe;
        fe.configure(10e6);
        std::vector<cf32> carriers;
        std::vector<uint8_t> bits;

        const std::vector<cf32> stage1 = buildStream(3, 15000.0, 4000);
        feedChunked(fe, stage1, 50000, carriers, bits);
        checkSlots("tracking stage1 (15 kHz)", carriers, bits, 3);

        carriers.clear();
        bits.clear();
        const std::vector<cf32> gap(120000, cf32(0, 0));
        feedChunked(fe, gap, 40000, carriers, bits);
        CHECK(carriers.empty() && bits.empty(), "gap unexpectedly produced %zu carriers", carriers.size());

        const std::vector<cf32> stage2 = buildStream(3, 42000.0, 4000);
        feedChunked(fe, stage2, 50000, carriers, bits);
        checkSlots("relock stage2 (42 kHz)", carriers, bits, 3);
    }

    printf("%s: %d failure(s)\n", g_fail ? "FAILED" : "ok", g_fail);
    return g_fail ? 1 : 0;
}
