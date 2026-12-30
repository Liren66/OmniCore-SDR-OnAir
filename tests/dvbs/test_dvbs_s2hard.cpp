// DVB-S2, the short way for strong frames (core/src/dvbs/dvbs_s2hard.h): the same bytes as demapper, LDPC and BCH decoder for every MODCOD, a damaged
// word is never taken for a good one, a noisy signal does not try it, and a signal that fades and comes back loses no frame against the normal path.
#include "dect2/common/stable_random.h"
#include "dect2/dsp/quant8.h"
#include "dect2/dvbs/dvbs_s2.h"
#include "dect2/dvbs/dvbs_testkit.h"
#include "../../core/src/dvbs/dvbs_carrier.h"
#include "../../core/src/dvbs/dvbs_s2hard.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <set>
#include <vector>

using namespace dect2;
using namespace dect2::dvbs;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

using Bits = std::vector<uint8_t>;
static std::mt19937 rng(20261230);
static Bits randomBits(int n) { Bits b((size_t)n); for (auto& v : b) v = rng() & 1; return b; }
static float sigma2Of(double esn0) { return (float)(0.5 * std::pow(10.0, -esn0 / 10)); }
static double rawErrors(int mod, int rate, const S2Dims& d, double esn0) { return s2RawSymbolErrors(mod, rate, d.xfecSymbols, sigma2Of(esn0)); }
static double switchOn(int mod, int rate, const S2Dims& d) { double e = 0; while (e < 60 && rawErrors(mod, rate, d, e) > kS2StrongErrors) e += 0.05; return e; }

static std::vector<cf32> frame(const Bits& fec, int mod, int rate, double esn0, float level) {
    static dect2::normal_distribution<float> nd;
    Bits il;
    s2BitInterleave(fec, mod, rate, il);
    std::vector<cf32> x((size_t)s2Dims(mod, rate, fec.size() == 16200).xfecSymbols);
    s2MapBits(il.data(), (int)il.size(), mod, rate, x.data());
    const float s = std::sqrt(sigma2Of(esn0));
    for (auto& z : x) { const float a = nd(rng), b = nd(rng); z = (z + cf32(s * a, s * b)) * level; }
    return x;
}

// ---- every MODCOD: slicing, code word check, BCH check and descrambling against demapper, bit deinterleaver, BCH decoder and scrambler
static void everyModcod() {
    int n = 0, never = 0;
    for (int mod = 0; mod < kS2Mods; mod++)
        for (int rate = 0; rate < kS2Rates + kS2xModcods; rate++)
            for (int sh = 0; sh < 2; sh++) {
                const S2Dims d = s2Dims(mod, rate, sh);
                if (!d.ok) continue;
                const double on = switchOn(mod, rate, d);
                if (on >= 60) {        // two rates of 256APSK have points closer together than the grid of the nearest points can tell apart: always the normal way
                    CHECK(mod == k256apsk, "%s %s: the short way is never tried", s2ModNameFor(mod, rate), s2RateName(rate));
                    never++;
                    continue;
                }
                const Bits sent = randomBits(d.kbch);
                Bits bb = sent, fec, got, normal;
                s2BbScramble(bb.data(), d.kbch);
                s2EncodeFec(bb, rate, sh, fec);
                const double es = on + 3;
                const float level = mod >= k16apsk ? 0.8f : 1.f;     // an APSK frame that is too weak, and the gain that puts it right
                std::vector<cf32> x = frame(fec, mod, rate, es, level);
                S2HardFrame w;
                w.slice(x.data(), mod, rate, sh, 1 / level);
                const bool ok = w.decode(rate, sh, got);
                for (auto& z : x) z /= level;
                std::vector<float> llr(x.size() * (size_t)d.bitsPerSym), dl((size_t)d.nldpc);
                s2Demap(x.data(), (int)x.size(), mod, rate, sigma2Of(es), llr.data());
                s2BitDeinterleaveLlr(llr.data(), d.nldpc, mod, rate, dl.data());
                Bits hard((size_t)d.nldpc);
                for (size_t i = 0; i < hard.size(); i++) hard[i] = dl[i] < 0;
                const int fixed = s2BchDecode(hard.data(), rate, sh, normal);
                if (fixed >= 0) s2BbScramble(normal.data(), d.kbch);
                CHECK(ok && fixed == 0 && got == normal && got == sent, "%s %s %s at %.1f dB: short way %d, normal way %d, bytes %s", s2ModNameFor(mod, rate), s2RateName(rate), sh ? "short" : "normal", es, ok, fixed,
                      got == normal ? "equal" : "DIFFERENT");
                n++;
            }
    CHECK(n > 90 && never <= 2, "only %d MODCODs, %d without the short way", n, never);
    printf("%d MODCODs: bytes of the short way = normal way (%d never take it)\n", n, never);
}

// ---- a damaged word: never good as it stands, and given out only when the BCH code brings the sent bytes back
static void damaged() {
    int words = 0;
    for (int sh = 0; sh < 2; sh++)
        for (int rate = 0; rate < kS2Rates; rate++) {
            const S2Dims d = s2Dims(kQpsk, rate, sh);
            if (!d.ok) continue;
            const LdpcCode& code = s2Ldpc(rate, sh);
            const Bits sent = randomBits(d.kbch);
            Bits bb = sent, fec, got;
            s2BbScramble(bb.data(), d.kbch);
            s2EncodeFec(bb, rate, sh, fec);
            S2HardFrame w;
            // bits that the channel turned: the word fails the parity checks. Ends and seams of the packed words, then anywhere.
            for (int pos : {0, 63, 64, 359, 360, d.kbch - 1, d.kbch, d.kldpc - 1, d.kldpc, d.kldpc + d.q - 1, d.nldpc - 1, -1, -1, -1, -2, -3, -8}) {
                w.pack(fec.data(), d.nldpc);
                std::set<int> at;
                if (pos >= 0) at.insert(pos); else while ((int)at.size() < -pos) at.insert((int)(rng() % (unsigned)d.nldpc));
                for (int p : at) w.words()[(size_t)p >> 6] ^= 1ull << (p & 63);
                CHECK(!w.decode(rate, sh, got), "%s %s: %zu wrong bits (first %d) taken for a good word", s2RateName(rate), sh ? "short" : "normal", at.size(), *at.begin());
                words++;
            }
            // a word of the LDPC code that is not one of the BCH code: what an LDPC decoder that ended on a wrong word leaves
            for (int e : {0, 1, 2, d.t - 1, d.t, d.t + 1, d.t + 4, 200}) {
                Bits bad(fec.begin(), fec.begin() + d.kldpc), full;
                std::set<int> at;
                while ((int)at.size() < e) at.insert((int)(rng() % (unsigned)d.kldpc));
                for (int p : at) bad[(size_t)p] ^= 1;
                full = bad;
                code.encode(full);
                w.pack(full.data(), d.nldpc);
                CHECK(w.isCodeWord(code), "%s %s: the encoder's word fails the parity checks", s2RateName(rate), sh ? "short" : "normal");
                CHECK(w.decode(rate, sh, got) == (e == 0), "%s %s: a word with %d BCH errors taken for a good one", s2RateName(rate), sh ? "short" : "normal", e);
                Bits ref;
                const int f = w.finish(full.data(), rate, sh, got), r = s2BchDecode(full.data(), rate, sh, ref);
                if (r >= 0) s2BbScramble(ref.data(), d.kbch);
                CHECK(f == r && (r < 0 || got == ref), "%s %s, %d errors: finish() %d, BCH decoder %d", s2RateName(rate), sh ? "short" : "normal", e, f, r);
                if (e <= d.t) CHECK(f == e && got == sent, "%s %s: %d errors not corrected to the sent bytes (%d)", s2RateName(rate), sh ? "short" : "normal", e, f);
                else CHECK(f != 0, "%s %s: %d errors not noticed", s2RateName(rate), sh ? "short" : "normal", e);
                words++;
            }
        }
    printf("%d damaged words: none taken for a good one\n", words);
}

// ---- the prediction: nothing near the threshold of a MODCOD, everything on a strong signal
static void prediction() {
    for (int mod = 0; mod < kS2Mods; mod++)
        for (int rate = 0; rate < kS2Rates + kS2xModcods; rate++)
            for (int sh = 0; sh < 2; sh++) {
                const S2Dims d = s2Dims(mod, rate, sh);
                if (!d.ok) continue;
                CHECK(rawErrors(mod, rate, d, s2QefEsN0(mod, rate, sh) + 3) > 2 * kS2StrongErrors, "%s %s: tried 3 dB above the threshold", s2ModNameFor(mod, rate), s2RateName(rate));
            }
    for (auto [mod, rate, es] : {std::tuple{(int)kQpsk, 5, 14.0}, {(int)k8psk, 8, 19.0}, {(int)k16apsk, 6, 22.0}, {(int)k32apsk, 8, 26.0}})
        CHECK(rawErrors(mod, rate, s2Dims(mod, rate, false), es) <= kS2StrongErrors, "%s %s: not tried at %.0f dB", s2ModName(mod), s2RateName(rate), es);
}

// ---- the whole receiver. `esn0(t)`: the level at t seconds
struct Out { Bits bytes; uint64_t packets = 0, bad = 0, ok = 0, lost = 0, tries = 0, passes = 0; };
template <class F> static Out receive(F esn0, double secs, bool reference) {
    dvbsReferencePath(reference);
    s2StrongTries = 0; s2StrongPasses = 0;
    RunConfig rc = makeRun(2, k8psk, 8, 2e6, 4e6, 200, secs);
    DvbsSignalConfig c = rc.sig;
    c.tx.pilots = true;
    uint64_t pn = 0;
    c.ts = [&pn](uint8_t* p) { testPacket(pn++, p); };
    DvbsSignal sig(c);
    DvbsReceiver rx;
    rx.setBlocking(true);
    rx.setComputeMode(0);
    rx.configure(c.sampleRate);
    rx.setSymbolRate(2e6);
    rx.setStandardHint(2);
    Out o;
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        o.bytes.insert(o.bytes.end(), p, p + 188 * n);
        o.packets += n;
        for (size_t i = 0; i < n; i++, p += 188) {
            uint8_t e[188];
            testPacket((uint64_t)p[4] << 24 | p[5] << 16 | p[6] << 8 | p[7], e);
            o.bad += memcmp(p, e, 188) != 0;
        }
    });
    std::mt19937 g(77);
    dect2::normal_distribution<float> nd;
    std::vector<cf32> x(16384);
    const size_t total = (size_t)(secs * c.sampleRate);
    for (size_t i = 0; i < total; i += x.size()) {
        const size_t n = std::min(x.size(), total - i);
        sig.generate(x.data(), n);
        // noise over the sample rate, twice the symbol rate
        const float s = (float)c.level * std::sqrt(2 * sigma2Of(esn0((double)i / c.sampleRate)));
        for (size_t k = 0; k < n; k++) { const float a = nd(g), b = nd(g); const cf32 z = x[k] + cf32(s * a, s * b); x[k] = cf32(quant8(z.real()), quant8(z.imag())); }
        rx.feed(x.data(), n);
    }
    rx.flush();
    DvbsTelemetry t;
    rx.telemetry(t, 0);
    o.ok = t.blocksOk; o.lost = t.blocksBad; o.tries = s2StrongTries; o.passes = s2StrongPasses;
    dvbsReferencePath(false);
    return o;
}
static void show(const char* what, const Out& o) {
    printf("%s: %llu packets (%llu damaged), frames %llu ok %llu lost, short way %llu of %llu\n", what, (unsigned long long)o.packets, (unsigned long long)o.bad, (unsigned long long)o.ok, (unsigned long long)o.lost,
           (unsigned long long)o.passes, (unsigned long long)o.tries);
}

int main() {
    everyModcod();
    damaged();
    prediction();

    // 28 dB, down to 12 dB (the threshold is 9.4 dB), up again
    const auto fade = [](double t) { return t < 1.2 ? 28.0 : t < 2.0 ? 28.0 - 20.0 * (t - 1.2) : t < 2.6 ? 12.0 : t < 3.4 ? 12.0 + 20.0 * (t - 2.6) : 28.0; };
    const Out a = receive(fade, 4.2, true), b = receive(fade, 4.2, false);
    show("fade, normal path", a);
    show("fade, short way  ", b);
    CHECK(a.tries == 0, "the reference path took the short way");
    CHECK(a.ok > 200 && a.lost == 0 && a.bad == 0, "the normal path loses frames in the fade: %llu ok, %llu lost", (unsigned long long)a.ok, (unsigned long long)a.lost);
    CHECK(b.ok == a.ok && b.lost == a.lost && b.bytes == a.bytes, "the fade costs frames with the short way: %llu ok, %llu lost", (unsigned long long)b.ok, (unsigned long long)b.lost);
    CHECK(b.passes * 10 > b.ok * 4, "the short way took only %llu of %llu frames", (unsigned long long)b.passes, (unsigned long long)b.ok);
    CHECK(b.tries > b.passes, "no frame failed the short way: the fade tests nothing");

    const Out w = receive([](double) { return 12.0; }, 1.6, false);
    show("12 dB            ", w);
    CHECK(w.ok > 40 && w.lost == 0 && w.bad == 0, "12 dB: %llu ok, %llu lost", (unsigned long long)w.ok, (unsigned long long)w.lost);
    CHECK(w.tries == 0, "a noisy signal tried the short way %llu times", (unsigned long long)w.tries);

    printf(fails ? "dvbs s2hard: %d FAILED\n" : "dvbs s2hard: all passed\n", fails);
    return fails ? 1 : 0;
}
