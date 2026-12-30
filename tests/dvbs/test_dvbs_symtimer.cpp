// The timing loop of fast DVB-S/S2 carriers takes the instants of eight symbols from one correction (SymbolTimer::setBlockLoop) and the equalizer filters in
// blocks. Checked here: how the input is cut into calls changes no symbol, the block loop recovers the same symbols as the loop that goes one symbol at a
// time (with a symbol rate offset to follow), and the equalizer's block filter equals the plain sum.
#include "../../core/src/dvbs/dvbs_dsp.h"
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

// QPSK shaped with a raised cosine's root at two samples per symbol, the symbols (1 + ppm) faster than nominal, with noise
static SplitBuf makeSignal(size_t symbols, double ppm, float noise) {
    std::mt19937 rng(7);
    std::normal_distribution<float> nd;
    std::vector<cf32> a(symbols + 32);
    for (auto& v : a) v = cf32((rng() & 1) ? 0.7071f : -0.7071f, (rng() & 1) ? 0.7071f : -0.7071f);
    const double alpha = 0.35, pi = 3.14159265358979;
    auto rrc = [&](double t) {
        if (std::fabs(t) < 1e-9) return 1 - alpha + 4 * alpha / pi;
        const double q = 4 * alpha * t;
        if (std::fabs(1 - q * q) < 1e-6) return alpha / std::sqrt(2.0) * ((1 + 2 / pi) * std::sin(pi / (4 * alpha)) + (1 - 2 / pi) * std::cos(pi / (4 * alpha)));
        return (std::sin(pi * t * (1 - alpha)) + q * std::cos(pi * t * (1 + alpha))) / (pi * t * (1 - q * q));
    };
    SplitBuf s;
    s.resize(symbols * 2);
    for (size_t i = 0; i < symbols * 2; i++) {
        const double t = 0.5 * (double)i * (1 + ppm * 1e-6) + 0.2;
        double re = 0, im = 0;
        for (long k = std::max(0L, (long)t - 9); k <= (long)t + 10 && k < (long)a.size(); k++) { const double h = rrc(t - (double)k); re += h * a[(size_t)k].real(); im += h * a[(size_t)k].imag(); }
        s.re[i] = (float)re + noise * nd(rng); s.im[i] = (float)im + noise * nd(rng);
    }
    return s;
}

static std::vector<cf32> runTimer(const SplitBuf& in, bool block, const std::vector<size_t>& cuts, double* offset = nullptr) {
    SymbolTimer t;
    t.configure(0.35, 6, 128);
    t.setLoop(0.004, 0.707);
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

int main() {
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
