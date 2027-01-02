// The timing loop of fast DVB-S/S2 carriers takes the instants of eight symbols from one correction (SymbolTimer::setBlockLoop) and the equalizer filters in
// blocks. Checked here: how the input is cut into calls changes no symbol, the block loop recovers the same symbols as the loop that goes one symbol at a
// time (with a symbol rate offset to follow), the equalizer's block filter equals the plain sum, the matched filter merged into the resampler gives the
// same symbols as the resampler and the filter one after the other, and the vector kernels of that path give the bits of the plain ones.
#include "../../core/src/dvbs/dvbs_dsp.h"
#include "../../core/src/dvbs/dvbs_simd.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace dect2;
using namespace dect2::dvbs;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// QPSK shaped with a raised cosine's root at `sps` samples per symbol, the symbols (1 + ppm) faster than nominal, with noise
static SplitBuf makeSignal(size_t symbols, double ppm, float noise, double sps = 2, double alpha = 0.35) {
    std::mt19937 rng(7);
    std::normal_distribution<float> nd;
    std::vector<cf32> a(symbols + 32);
    for (auto& v : a) v = cf32((rng() & 1) ? 0.7071f : -0.7071f, (rng() & 1) ? 0.7071f : -0.7071f);
    const double pi = 3.14159265358979;
    auto rrc = [&](double t) {
        if (std::fabs(t) < 1e-9) return 1 - alpha + 4 * alpha / pi;
        const double q = 4 * alpha * t;
        if (std::fabs(1 - q * q) < 1e-6) return alpha / std::sqrt(2.0) * ((1 + 2 / pi) * std::sin(pi / (4 * alpha)) + (1 - 2 / pi) * std::cos(pi / (4 * alpha)));
        return (std::sin(pi * t * (1 - alpha)) + q * std::cos(pi * t * (1 + alpha))) / (pi * t * (1 - q * q));
    };
    SplitBuf s;
    s.resize((size_t)((double)symbols * sps));
    for (size_t i = 0; i < s.size(); i++) {
        const double t = (double)i / sps * (1 + ppm * 1e-6) + 0.2;
        double re = 0, im = 0;
        for (long k = std::max(0L, (long)t - 9); k <= (long)t + 10 && k < (long)a.size(); k++) { const double h = rrc(t - (double)k); re += h * a[(size_t)k].real(); im += h * a[(size_t)k].imag(); }
        s.re[i] = (float)re + noise * nd(rng); s.im[i] = (float)im + noise * nd(rng);
    }
    return s;
}

static std::vector<cf32> runTimer(const SplitBuf& in, bool block, const std::vector<size_t>& cuts, double* offset = nullptr, bool matched = false, double bnT = 0.004, double alpha = 0.35) {
    SymbolTimer t;
    if (matched) t.configureMatched(alpha, 128); else t.configure(alpha, 6, 128);
    t.setLoop(bnT, 0.707);
    t.setBlockLoop(block);
    std::vector<cf32> out;
    for (size_t i = 0, c = 0; i < in.size();) {
        const size_t m = std::min(cuts[c++ % cuts.size()], in.size() - i);
        SplitBuf p;
        p.re.assign(in.re.begin() + (std::ptrdiff_t)i, in.re.begin() + (std::ptrdiff_t)(i + m));
        p.im.assign(in.im.begin() + (std::ptrdiff_t)i, in.im.begin() + (std::ptrdiff_t)(i + m));
        t.process(p, out);
        i += m;
    }
    if (offset) *offset = t.rateOffset();
    return out;
}

// The kernels of the matched filtered path: every variant this processor has against the plain code, bit by bit
static void checkKernels() {
    std::mt19937 rng(3);
    std::normal_distribution<float> nd;
    std::vector<float> bank(128 * 8), xr(200), xi(200);
    for (auto* v : {&bank, &xr, &xi}) for (float& f : *v) f = nd(rng);
    int differ = 0, avx2 = 0;
    for (int n = 0; n < 2000; n++) {
        const double t = 8 + (rng() % 100000) * 1e-3, step = 2.0 + ((int)(rng() % 2001) - 1000) * 1e-4;
        InterpBlock a, b;
        interp8Scalar(bank.data(), 128, xr.data(), xi.data(), t, step, a);
        interp8(bank.data(), 128, xr.data(), xi.data(), t, step, b);
        differ += memcmp(&a, &b, sizeof a) != 0;
#if defined(DVBS_AVX2_DOT)
        if (cpuHasAvx2()) { interp8Avx2(bank.data(), 128, xr.data(), xi.data(), t, step, b); differ += memcmp(&a, &b, sizeof a) != 0; avx2 = 1; }
#endif
        const float p = nd(rng), q = nd(rng);
        float sy[16];
        double err = 0, pw = 0;
        const GardnerSum g = gardner8(a, p, q, 0.7f, 1.3f, sy);
        for (int k = 0; k < 8; k++) {
            const double dr = a.v[0][k] - (k ? a.v[0][k - 1] : p), di = a.v[1][k] - (k ? a.v[1][k - 1] : q);
            err += std::max(-2.0, std::min(2.0, (a.v[2][k] * dr + a.v[3][k] * di) * 0.7));
            pw += (double)a.v[0][k] * a.v[0][k] + (double)a.v[1][k] * a.v[1][k];
            if (sy[2 * k] != a.v[0][k] * 1.3f || sy[2 * k + 1] != a.v[1][k] * 1.3f) differ++;
        }
        if (std::fabs(g.err - err) > 1e-4 || std::fabs(g.power - pw) > 1e-4 * (1 + pw)) differ++;
    }
    CHECK(differ == 0, "%d blocks differ between the kernels", differ);
    printf("kernels: %d differ, AVX2 %s\n", differ, avx2 ? "checked" : "not on this processor");
}

int main() {
    checkKernels();
    const SplitBuf in = makeSignal(60000, 80, 0.05f);
    double offBlock = 0, offOne = 0;
    const auto whole = runTimer(in, true, {in.size()}, &offBlock);
    const auto cut = runTimer(in, true, {4096, 1, 777, 13, 9000, 2, 31});
    const auto one = runTimer(in, false, {in.size()}, &offOne);
    CHECK(whole.size() > 59000 && whole.size() == cut.size(), "%zu symbols in one call, %zu in many", whole.size(), cut.size());
    CHECK(memcmp(whole.data(), cut.data(), std::min(whole.size(), cut.size()) * sizeof(cf32)) == 0, "the symbols depend on how the input is cut");
    CHECK(one.size() >= whole.size() && one.size() - whole.size() <= 8, "%zu symbols against %zu one at a time", whole.size(), one.size());
    double err = 0, evm[2] = {0, 0};
    size_t n = 0;
    for (size_t i = 20000; i < std::min(whole.size(), one.size()); i++, n++) {
        err += std::norm(whole[i] - one[i]);
        const cf32* v[2] = {&whole[i], &one[i]};
        for (int k = 0; k < 2; k++) evm[k] += std::pow(std::fabs(v[k]->real()) - 0.7071, 2) + std::pow(std::fabs(v[k]->imag()) - 0.7071, 2);
    }
    const double dDb = 10 * std::log10(err / (double)n), e0 = 10 * std::log10(evm[0] / (double)n), e1 = 10 * std::log10(evm[1] / (double)n);
    printf("block loop: %.1f dB from the single loop, error of the symbols %.2f dB against %.2f dB, rate offset %.1f against %.1f ppm\n", dDb, e0, e1, offBlock * 1e6, offOne * 1e6);
    CHECK(dDb < -35, "the block loop's symbols are %.1f dB away", dDb);
    CHECK(e0 < e1 + 0.05, "symbol error %.2f dB, one at a time %.2f dB", e0, e1);

    // the matched filter inside the resampler against resampler and filter one after the other
    for (const double bnT : {0.004, 0.001}) {
        const auto ref = runTimer(in, false, {in.size()}, nullptr, false, bnT);
        PolyResampler rs;
        rs.configureMatched(1.0, 0.35, 6, 256);
        SplitBuf two;
        rs.process(in, in.size(), two);
        const auto all = runTimer(two, true, {two.size()}, nullptr, true, bnT);
        const auto parts = runTimer(two, true, {4096, 1, 777, 13, 9000, 2, 31}, nullptr, true, bnT);
        CHECK(all.size() > 59000 && all.size() == parts.size() && memcmp(all.data(), parts.data(), all.size() * sizeof(cf32)) == 0, "merged filter: the symbols depend on how the input is cut");
        // the two paths start at different samples: the lag that fits best
        double best = 1e9, ea = 0, eb = 0;
        for (long lag = -8; lag <= 8; lag++) {
            double d = 0;
            for (size_t i = 30000; i < 55000; i++) d += std::norm(all[i] - ref[(size_t)((long)i + lag)]);
            best = std::min(best, d / 25000);
        }
        for (size_t i = 30000; i < 55000; i++) {
            ea += std::pow(std::fabs(all[i].real()) - 0.7071, 2) + std::pow(std::fabs(all[i].imag()) - 0.7071, 2);
            eb += std::pow(std::fabs(ref[i].real()) - 0.7071, 2) + std::pow(std::fabs(ref[i].imag()) - 0.7071, 2);
        }
        printf("merged filter, loop %.3f: %.1f dB from the two passes, error of the symbols %.2f dB against %.2f dB\n", bnT, 10 * std::log10(best), 10 * std::log10(ea / 25000), 10 * std::log10(eb / 25000));
        CHECK(10 * std::log10(best) < -35, "merged filter: %.1f dB away", 10 * std::log10(best));
        CHECK(ea < eb * 1.02, "merged filter: symbol error %.4g against %.4g", ea / 25000, eb / 25000);
    }

    // the same at ratios that use every row of the filter bank and make it longer (above 1), and at other roll-offs
    for (const double alpha : {0.35, 0.20, 0.05})
        for (const double ratio : {0.683, 0.911, 1.117}) {
            const SplitBuf wide = makeSignal(60000, 80, 0.05f, 2 * ratio, alpha);
            double e[2];
            for (int k = 0; k < 2; k++) {
                PolyResampler rs;
                if (k == 0) rs.configureMatched(ratio, alpha, 6, 256); else rs.configure(ratio, 256);
                SplitBuf two;
                rs.process(wide, wide.size(), two);
                const auto y = runTimer(two, k == 0, {two.size()}, nullptr, k == 0, 0.004, alpha);
                CHECK(y.size() > 59000, "ratio %.3f: %zu symbols", ratio, y.size());
                e[k] = 0;
                for (size_t i = 30000; i < 55000 && i < y.size(); i++) e[k] += std::pow(std::fabs(y[i].real()) - 0.7071, 2) + std::pow(std::fabs(y[i].imag()) - 0.7071, 2);
                e[k] = 10 * std::log10(e[k] / 25000);
            }
            printf("roll-off %.2f, ratio %.3f: error of the symbols %.2f dB merged, %.2f dB in two passes\n", alpha, ratio, e[0], e[1]);
            CHECK(e[0] < e[1] + 0.2, "roll-off %.2f, ratio %.3f: symbol error %.2f dB, in two passes %.2f dB", alpha, ratio, e[0], e[1]);
        }

    // the equalizer with fixed taps against the plain sum
    float wr[CmaEqualizer::kTaps], wi[CmaEqualizer::kTaps];
    for (int j = 0; j < CmaEqualizer::kTaps; j++) { wr[j] = j == CmaEqualizer::kHalf ? 0.9f : 0.03f * (float)(j - 3); wi[j] = 0.02f * (float)(5 - j); }
    CmaEqualizer eq;
    eq.setEnabled(true);
    eq.setTaps(wr, wi, true);
    std::vector<cf32> y = one;
    eq.process(y.data(), y.size());
    double worst = 0;
    for (size_t i = CmaEqualizer::kTaps; i < y.size(); i++) {
        double re = 0, im = 0;
        for (int j = 0; j < CmaEqualizer::kTaps; j++) { const cf32 x = one[i + (size_t)j + 1 - CmaEqualizer::kTaps]; re += (double)wr[j] * x.real() - (double)wi[j] * x.imag(); im += (double)wr[j] * x.imag() + (double)wi[j] * x.real(); }
        worst = std::max({worst, std::fabs(re - y[i].real()), std::fabs(im - y[i].imag())});
    }
    CHECK(worst < 2e-6, "the equalizer is %.2g away from the plain sum", worst);
    printf(fails ? "dvbs symtimer: %d FAILED\n" : "dvbs symtimer: all passed\n", fails);
    return fails ? 1 : 0;
}
