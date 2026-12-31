// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/diag.h"
#include "dect2/atsc3/atsc3_subframe.h"
#include "atsc3_tables.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <tuple>

namespace dect2 {
namespace atsc3 {

namespace {

// The carriers next to the centre are spoilt by the receiver's DC offset and not used as pilots.
bool nearCentre(int k, int noc) { return noc > 64 && std::abs(k - (noc - 1) / 2) <= 1; }

const int kDx[16] = {3, 3, 4, 4, 6, 6, 8, 8, 12, 12, 16, 16, 24, 24, 32, 32};
const int kDy[16] = {2, 4, 2, 4, 2, 4, 2, 4, 2, 4, 2, 4, 2, 4, 2, 4};

// Table 9.14: pilot power in dB for boost 0..4, per pattern
const double kBoostDb[16][5] = {
    {0, 0, 1.4, 2.2, 2.9}, {0, 1.4, 2.9, 3.8, 4.4}, {0, 0.6, 2.1, 3.0, 3.6}, {0, 2.1, 3.6, 4.4, 5.1},
    {0, 1.6, 3.1, 4.0, 4.6}, {0, 3.0, 4.5, 5.4, 6.0}, {0, 2.2, 3.8, 4.6, 5.3}, {0, 3.6, 5.1, 6.0, 6.6},
    {0, 3.2, 4.7, 5.6, 6.2}, {0, 4.5, 6.0, 6.9, 7.5}, {0, 3.8, 5.3, 6.2, 6.8}, {0, 5.2, 6.7, 7.6, 8.2},
    {0, 4.7, 6.2, 7.1, 7.7}, {0, 6.1, 7.6, 8.5, 9.1}, {0, 5.4, 6.9, 7.7, 8.4}, {0, 6.7, 8.2, 9.1, 9.7}};

// Table D.1.4: additional continual pilots that may be scattered pilot positions; `paren` entries are not used for odd Cred_coeff
struct Acp { int idx; bool paren; };
struct AcpSet { std::vector<Acp> k8, k16, k32; };

const AcpSet& acpFor(int pattern) {
    static const AcpSet sets[16] = {
        /* SP3_2  */ {{{1731, false}}, {{3471, false}}, {{6939, false}}},
        /* SP3_4  */ {{{1731, false}, {2886, false}, {5733, false}}, {{3471, false}, {5778, false}, {11469, false}}, {}},
        /* SP4_2  */ {{{1732, false}}, {{3460, false}}, {}},
        /* SP4_4  */ {{{1732, false}, {2888, false}, {5724, false}}, {{3460, false}, {5768, false}, {11452, false}}, {}},
        /* SP6_2  */ {{{1734, false}}, {{3462, false}}, {{6942, false}}},
        /* SP6_4  */ {{{1734, false}, {2892, false}, {5730, false}}, {{3462, false}, {5772, false}, {11466, false}}, {}},
        /* SP8_2  */ {{{1736, false}}, {{3464, false}}, {{6920, false}}},
        /* SP8_4  */ {{{1736, false}, {2896, false}, {5720, false}}, {{3464, false}, {5776, false}, {11448, false}}, {}},
        /* SP12_2 */ {{{1740, false}}, {{3468, false}}, {{6924, false}}},
        /* SP12_4 */ {{{1740, false}, {2904, false}, {5748, false}}, {{3468, false}, {5784, false}, {11460, false}}, {}},
        /* SP16_2 */ {{{1744, false}}, {{3472, false}}, {{6928, false}}},
        /* SP16_4 */ {{{1744, false}, {2912, true}, {5744, true}}, {{3472, false}, {5792, false}, {11440, false}}, {}},
        /* SP24_2 */ {{}, {{3480, false}}, {{6936, false}}},
        /* SP24_4 */ {{}, {{3480, false}, {5808, false}, {11496, false}}, {}},
        /* SP32_2 */ {{{1696, true}}, {{3488, false}}, {{6944, false}}},
        /* SP32_4 */ {{}, {{3488, false}, {5824, true}, {11488, true}}, {}},
    };
    return sets[pattern];
}

std::vector<int> additionalCps(const SubframeParams& s) {
    std::vector<int> v;
    const AcpSet& a = acpFor(s.spPattern);
    const auto& list = s.fftSize == 8192 ? a.k8 : s.fftSize == 16384 ? a.k16 : a.k32;
    for (auto& e : list) if (!(e.paren && (s.cred & 1))) v.push_back(e.idx);
    if (s.fftSize == 8192 && s.spPattern == 15) {   // Table D.1.5, 8K with SP32_4
        static const int c0[] = {1696, 2880, 5728}, c2[] = {1696, 2880}, c3[] = {1696, 2880, 5728}, c4[] = {1696, 2880, 5728};
        if (s.cred == 0) v.assign(c0, c0 + 3);
        else if (s.cred == 1) v.clear();
        else if (s.cred == 2) v.assign(c2, c2 + 2);
        else if (s.cred == 3) v.assign(c3, c3 + 3);
        else v.assign(c4, c4 + 3);
    }
    return v;
}

} // namespace

int spDx(int p) { return kDx[p & 15]; }
int spDy(int p) { return kDy[p & 15]; }

double spAmplitude(const SubframeParams& s) { return std::pow(10.0, kBoostDb[s.spPattern & 15][std::min(std::max(s.spBoost, 0), 4)] / 20.0); }

int guardFromCode(int c) {
    static const int g[16] = {0, 192, 384, 512, 768, 1024, 1536, 2048, 2432, 3072, 3648, 4096, 4864, 0, 0, 0};
    return g[c & 15];
}

int fftFromCode(int c) { return c == 0 ? 8192 : c == 1 ? 16384 : c == 2 ? 32768 : 0; }

bool isBoundarySymbol(const SubframeParams& s, int l) { return (l == 0 && s.sbsFirst) || (l == s.numSymbols - 1 && s.sbsLast); }

std::vector<uint8_t> subframeCarrierKinds(const SubframeParams& s, int l) {
    const int noc = numCarriers(s.fftSize, s.cred);
    std::vector<uint8_t> kind(noc, 0);
    const int dx = spDx(s.spPattern), dy = spDy(s.spPattern);
    if (isBoundarySymbol(s, l)) {
        for (int k = 0; k < noc; k += dx) kind[k] = 1;
    } else {
        const int ph = dx * (l % dy), per = dx * dy;
        for (int k = 0; k < noc; k++) if (k % per == ph) kind[k] = 1;
    }
    for (int k : continualPilots(s.fftSize, s.cred)) kind[k] = 2;
    if (!isBoundarySymbol(s, l))
        for (int k : additionalCps(s)) if (k < noc && kind[k] == 0) kind[k] = 3;
    kind[0] = 4;
    kind[noc - 1] = 4;
    return kind;
}

int subframeDataCells(const SubframeParams& s, int l) {
    auto k = subframeCarrierKinds(s, l);
    int n = 0;
    for (auto v : k) n += v == 0;
    return n;
}

int subframeActiveCells(const SubframeParams& s, int l) {
    int n = subframeDataCells(s, l);
    return isBoundarySymbol(s, l) ? n - s.sbsNullCells : n;
}

std::vector<cf32> modulateSubframeSymbol(const SubframeParams& s, int l, const std::vector<cf32>& cells) {
    const int noc = numCarriers(s.fftSize, s.cred);
    auto kind = subframeCarrierKinds(s, l);
    auto r = referenceSequence(noc);
    const double asp = spAmplitude(s), acp = continualPilotAmplitude();
    std::vector<int> dk;
    for (int k = 0; k < noc; k++) if (kind[k] == 0) dk.push_back(k);
    const int nd = (int)dk.size();
    // frequency interleaver on all data cells of the symbol
    std::vector<cf32> inter(nd, cf32(0, 0));
    auto cell = [&](int i) { return i < (int)cells.size() ? cells[i] : cf32(0, 0); };
    if (s.freqInterleaver) {
        const int fl = l + s.fiOffset;
        auto h = frequencyInterleaverSequence(s.fftSize, nd, fl);
        if (s.fftSize == 32768 && (fl % 2) == 0) { for (int q = 0; q < nd; q++) inter[h[q]] = cell(q); }
        else { for (int q = 0; q < nd; q++) inter[q] = cell(h[q]); }
    } else {
        for (int q = 0; q < nd; q++) inter[q] = cell(q);
    }
    std::vector<cf32> c(noc, cf32(0, 0));
    for (int q = 0; q < nd; q++) c[dk[q]] = inter[q];
    for (int k = 0; k < noc; k++) {
        if (kind[k] == 0) continue;
        double a = kind[k] == 2 ? acp : asp;
        c[k] = cf32((float)(2 * a * (0.5 - r[k])), 0);
    }
    double power = 0;
    for (auto& v : c) power += std::norm(v);
    const float scale = (float)(1.0 / std::sqrt(power));
    const int N = s.fftSize, G = s.guard;
    std::vector<cf32> bins(N, cf32(0, 0));
    const int mid = (noc - 1) / 2;
    for (int k = 0; k < noc; k++) bins[((k - mid) % N + N) % N] = c[k] * scale;
    Fft fft(N);
    fft.inverse(bins.data());
    std::vector<cf32> out(G + N);
    for (int i = 0; i < G; i++) out[i] = bins[N - G + i];
    for (int i = 0; i < N; i++) out[G + i] = bins[i];
    return out;
}

namespace {

// What the symbols of one kind (the place in the pilot pattern's period, or a boundary symbol) have in common.
struct SymbolPlan {
    int noc = 0, mid = 0;
    std::vector<int> dk;       // data carriers
    // every usable pilot: its carrier, 1 / its value, and for the stretch to the next one the shares of the two estimates' powers and of their product
    // in the power of the straight line between them
    std::vector<int> pk;
    std::vector<float> pinv, sa, sb, sc;
    std::vector<uint8_t> close;   // the next pilot is close enough to compare with it for the noise
    // the pattern's own comb: carriers k0 + D i, 1 / pilot value (0: not usable); `inner` leaves out the two edge pilots
    int D = 1, k0 = 0, M = 0;
    std::vector<float> combInv;
    std::vector<uint8_t> comb, inner;
    std::vector<float> gridInv;   // 1 / pilot value on every dx-th carrier, 0 where this symbol has no pilot
};

std::shared_ptr<const SymbolPlan> symbolPlan(const SubframeParams& s, int l) {
    const bool bnd = isBoundarySymbol(s, l);
    const int dx = spDx(s.spPattern), dy = spDy(s.spPattern);
    static std::mutex mu;
    static std::map<std::tuple<int, int, int, int, int>, std::shared_ptr<const SymbolPlan>> cache;
    const auto key = std::make_tuple(s.fftSize, s.cred, s.spPattern, s.spBoost, bnd ? -1 : l % dy);
    std::lock_guard<std::mutex> lk(mu);
    auto it = cache.find(key);
    if (it != cache.end()) return it->second;
    auto p = std::make_shared<SymbolPlan>();
    const auto kind = subframeCarrierKinds(s, l);
    const int noc = p->noc = (int)kind.size();
    p->mid = (noc - 1) / 2;
    const auto r = referenceSequence(noc);
    const double asp = spAmplitude(s), acp = continualPilotAmplitude();
    auto inv = [&](int k) { return 1.f / (float)(2 * (kind[(size_t)k] == 2 ? acp : asp) * (0.5 - r[(size_t)k])); };
    for (int k = 0; k < noc; k++) {
        if (kind[(size_t)k] == 0) p->dk.push_back(k);
        else if (!nearCentre(k, noc)) { p->pk.push_back(k); p->pinv.push_back(inv(k)); }
    }
    for (size_t i = 0; i + 1 < p->pk.size(); i++) {
        const int gap = p->pk[i + 1] - p->pk[i];
        const double L = gap;   // sums over the carriers 1..L after the pilot
        p->sa.push_back((float)((L - 1) * (2 * L - 1) / (6 * L)));
        p->sb.push_back((float)((L + 1) * (2 * L + 1) / (6 * L)));
        p->sc.push_back((float)((L * L - 1) / (3 * L)));
        p->close.push_back(gap <= 2 * dx);
    }
    p->D = bnd ? dx : dx * dy;
    p->k0 = bnd ? 0 : dx * (l % dy);
    for (int k = p->k0; k < noc; k += p->D) {
        const int kd = kind[(size_t)k];
        const bool on = (kd == 1 || kd == 2 || kd == 4) && !nearCentre(k, noc);
        p->combInv.push_back(on ? inv(k) : 0.f);
        p->comb.push_back(on);
        p->inner.push_back(on && kd != 4);
    }
    p->M = (int)p->comb.size();
    for (int k = 0; k < noc; k += dx) {
        const int kd = kind[(size_t)k];
        p->gridInv.push_back((kd == 1 || kd == 2 || kd == 4) && !nearCentre(k, noc) ? inv(k) : 0.f);
    }
    if (cache.size() > 200) cache.clear();
    cache[key] = p;
    return p;
}

struct Work {
    std::vector<float> re, im, w;
    std::vector<cf32> ph, est, a;
    std::vector<uint8_t> ok;
};
Work& work() { static thread_local Work w; return w; }

// The unit phasor that turns symbol `from` onto `to` (the common phase between two symbols): from the impulse responses when both have one (the
// sum of products over the delays is the one over the carriers), else from the carriers.
cf32 commonPhase(const SymbolRx& to, const SymbolRx& from) {
    float re = 0, im = 0;
    auto add = [&](const cf32& a, const cf32& b) { re += a.real() * b.real() + a.imag() * b.imag(); im += a.imag() * b.real() - a.real() * b.imag(); };
    if (!to.taps.c.empty() && !from.taps.c.empty()) {
        const CirTaps &a = to.taps, &b = from.taps;
        for (int n = std::max(-a.pre, -b.pre); n < std::min((int)a.c.size() - a.pre, (int)b.c.size() - b.pre); n++) add(a.c[(size_t)(n + a.pre)], b.c[(size_t)(n + b.pre)]);
    } else {
        if (to.hch.empty() || to.hch.size() != from.hch.size()) return cf32(1, 0);
        for (size_t k = 0; k < to.hch.size(); k++) add(to.hch[k], from.hch[k]);
    }
    const float m = std::sqrt(re * re + im * im);
    return m > 0 ? cf32(re / m, im / m) : cf32(1, 0);
}

} // namespace

bool receiveSymbol(const SubframeParams& s, int l, const cf32* x, SymbolRx& rx) {
    const auto plan = symbolPlan(s, l);
    const SymbolPlan& p = *plan;
    const int noc = p.noc, mid = p.mid, N = s.fftSize;
    Work& w = work();
    rx.hch.clear();
    rx.taps.c.clear();
    if (p.pk.size() < 2) {
        DIAG_DEBUG_EVERY(712577, 10.0, "An ATSC 3.0 data symbol has %zu usable scattered pilots (at least 2 needed), so the frame cannot be equalised.", p.pk.size());
        return false;
    }
    {
        w.re.resize((size_t)N);
        w.im.resize((size_t)N);
        const float* v = reinterpret_cast<const float*>(x + s.guard);
        float* __restrict re = w.re.data();
        float* __restrict im = w.im.data();
        for (int i = 0; i < N; i++) { re[i] = v[2 * i]; im[i] = v[2 * i + 1]; }
        int lg = 0;
        while ((1 << lg) < N) lg++;
        fftSplit(re, im, lg, false);
        rx.y.resize((size_t)noc);
        float* __restrict y = reinterpret_cast<float*>(rx.y.data());
        for (int k = 0; k < mid; k++) { y[2 * k] = re[N - mid + k]; y[2 * k + 1] = im[N - mid + k]; }
        for (int k = 0; k < noc - mid; k++) { y[2 * (mid + k)] = re[k]; y[2 * (mid + k) + 1] = im[k]; }
    }
    const size_t np = p.pk.size();
    w.ph.resize(np);
    for (size_t i = 0; i < np; i++) w.ph[i] = rx.y[(size_t)p.pk[i]] * p.pinv[i];
    const double asp = spAmplitude(s);
    {   // noise from the difference of neighbouring pilot estimates, brought to the scale of a data cell
        double diff = 0, power = std::norm(w.ph[0]);
        int n = 0;
        for (size_t i = 0; i + 1 < np; i++) {
            const cf32 a = w.ph[i], b = w.ph[i + 1];
            power += std::norm(a) * p.sa[i] + std::norm(b) * p.sb[i] + (a.real() * b.real() + a.imag() * b.imag()) * p.sc[i];
            if (!p.close[i]) continue;
            diff += std::norm(b - a) / 2.0;
            n++;
        }
        power /= noc;
        rx.nv = n && power > 0 ? (float)(diff / n * asp * asp / power) : 0.f;
    }
    w.est.resize((size_t)p.M);
    auto readComb = [&] { for (int i = 0; i < p.M; i++) w.est[(size_t)i] = rx.y[(size_t)(p.k0 + p.D * i)] * p.combInv[(size_t)i]; };
    // Echoes raise the pilot differences above; the part of the impulse response without paths shows the noise alone.
    rx.nvCir = 0;
    if (l % 4 == 0) {
        readComb();
        const float share = cirNoiseShare(N, p.D, w.est.data(), p.comb.data(), p.M);
        if (share > 0 && share < 0.999f) rx.nvCir = (float)(asp * asp * share / (1 - share));
    }
    // below about 25 dB the pilot noise of the interpolation is the larger part of the loss: take the response from the pilot comb and drop its noise taps
    if (rx.nv > 3e-3f) {
        readComb();
        if (cirTaps(N, p.D, p.k0 - mid, w.est.data(), p.inner.data(), p.M, rx.taps)) return true;
    }
    rx.hch.resize((size_t)noc);
    float* __restrict h = reinterpret_cast<float*>(rx.hch.data());
    h[0] = w.ph[0].real();
    h[1] = w.ph[0].imag();
    for (size_t i = 0; i + 1 < np; i++) {
        const int k0 = p.pk[i], L = p.pk[i + 1] - k0;
        const float ar = w.ph[i].real(), ai = w.ph[i].imag(), dr = (w.ph[i + 1].real() - ar) / (float)L, di = (w.ph[i + 1].imag() - ai) / (float)L;
        for (int t = 1; t <= L; t++) { h[2 * (k0 + t)] = ar + dr * (float)t; h[2 * (k0 + t) + 1] = ai + di * (float)t; }
    }
    return true;
}

void channelOfSymbol(const SubframeParams& s, SymbolRx& rx) {
    if (rx.hch.empty() && !rx.taps.c.empty()) tapsToCarriers(s.fftSize, numCarriers(s.fftSize, s.cred), rx.taps, rx.hch);
}

bool timeCombChannel(const SubframeParams& s, const std::vector<SymbolRx>& rx, int l, std::vector<cf32>& hch) {
    const int dx = spDx(s.spPattern), dy = spDy(s.spPattern), count = (int)rx.size();
    if (dy < 2 || dy > 4 || count < 2 || l < 0 || l >= count || isBoundarySymbol(s, l)) return false;
    const int noc = numCarriers(s.fftSize, s.cred);
    const int lo = std::max(0, l - dy), hi = std::min(count - 1, l + dy), rows = hi - lo + 1, own = l - lo;
    std::shared_ptr<const SymbolPlan> plan[9];
    const float* inv[9];
    const cf32* y[9];
    cf32 turn[9];
    for (int q = 0; q < rows; q++) {
        const SymbolRx& r = rx[(size_t)(lo + q)];
        plan[q] = symbolPlan(s, lo + q);
        inv[q] = plan[q]->gridInv.data();
        y[q] = r.y.data();
        turn[q] = q == own ? cf32(1, 0) : commonPhase(rx[(size_t)l], r);
    }
    Work& w = work();
    const int M = (int)plan[own]->gridInv.size();
    w.est.assign((size_t)M, cf32(0, 0));
    w.ok.assign((size_t)M, 0);
    auto pilot = [&](int q, int i) {
        const cf32 v = y[q][(size_t)(i * dx)];
        const float a = v.real() * inv[q][i], b = v.imag() * inv[q][i], c = turn[q].real(), d = turn[q].imag();
        return cf32(a * c - b * d, a * d + b * c);
    };
    for (int i = 0; i < M; i++) {
        if (inv[own][i] != 0) {
            w.est[(size_t)i] = pilot(own, i);
        } else {
            int a = own - 1, b = own + 1;
            while (a >= 0 && inv[a][i] == 0) a--;
            while (b < rows && inv[b][i] == 0) b++;
            if (a >= 0 && b < rows) {
                const float t = (float)(own - a) / (float)(b - a);
                w.est[(size_t)i] = pilot(a, i) * (1 - t) + pilot(b, i) * t;
            } else if (a >= 0) w.est[(size_t)i] = pilot(a, i);
            else if (b < rows) w.est[(size_t)i] = pilot(b, i);
            else continue;
        }
        w.ok[(size_t)i] = 1;
    }
    CirTaps t;
    if (!cirTaps(s.fftSize, dx, -((noc - 1) / 2), w.est.data(), w.ok.data(), M, t)) return false;
    tapsToCarriers(s.fftSize, noc, t, hch);
    return true;
}

void symbolCells(const SubframeParams& s, int l, const SymbolRx& rx, const std::vector<cf32>& hch, std::vector<cf32>& cells, std::vector<float>* weights) {
    const auto plan = symbolPlan(s, l);
    const int noc = plan->noc;
    const std::vector<int>& dk = plan->dk;
    Work& w = work();
    w.a.resize((size_t)noc);
    w.w.resize((size_t)noc);
    const float* h = reinterpret_cast<const float*>(hch.data());
    const float* y = reinterpret_cast<const float*>(rx.y.data());
    float* __restrict a = reinterpret_cast<float*>(w.a.data());
    float* __restrict p = w.w.data();
    for (int k = 0; k < noc; k++) p[k] = h[2 * k] * h[2 * k] + h[2 * k + 1] * h[2 * k + 1];
    double hm = 0;
    for (int k = 0; k < noc; k++) hm += p[k];
    const float lim = (float)(0.1 * hm / noc), inv = hm > 0 ? (float)(noc / hm) : 0.f;   // carriers this far under the mean are erased
    for (int k = 0; k < noc; k++) {
        const float g = p[k] < lim || p[k] == 0 ? 0.f : 1.f / p[k];
        a[2 * k] = (y[2 * k] * h[2 * k] + y[2 * k + 1] * h[2 * k + 1]) * g;
        a[2 * k + 1] = (y[2 * k + 1] * h[2 * k] - y[2 * k] * h[2 * k + 1]) * g;
        p[k] = g == 0 ? 0.f : std::min(8.f, p[k] * inv);   // the cell's noise is the symbol's times mean |h|^2 / |h|^2
    }
    const int nd = (int)dk.size();
    cells.resize((size_t)nd);
    if (weights) weights->resize((size_t)nd);
    float* cw = weights ? weights->data() : nullptr;
    if (!s.freqInterleaver) {
        for (int q = 0; q < nd; q++) { cells[(size_t)q] = w.a[(size_t)dk[(size_t)q]]; if (cw) cw[q] = p[dk[(size_t)q]]; }
        return;
    }
    const int fl = l + s.fiOffset;
    const auto seq = frequencyInterleaverShared(s.fftSize, nd, fl);
    const int* i = seq->data();
    if (s.fftSize == 32768 && (fl % 2) == 0) { for (int q = 0; q < nd; q++) { const int k = dk[(size_t)i[q]]; cells[(size_t)q] = w.a[(size_t)k]; if (cw) cw[q] = p[k]; } }
    else { for (int q = 0; q < nd; q++) { const int k = dk[(size_t)q]; cells[(size_t)i[q]] = w.a[(size_t)k]; if (cw) cw[i[q]] = p[k]; } }
}

bool demodulateSubframeSymbol(const SubframeParams& s, int l, const cf32* x, std::vector<cf32>& cells, float* noiseVar) {
    SymbolRx rx;
    if (!receiveSymbol(s, l, x, rx)) return false;
    channelOfSymbol(s, rx);
    symbolCells(s, l, rx, rx.hch, cells);
    if (noiseVar) *noiseVar = rx.nv;
    return true;
}

} // namespace atsc3
} // namespace dect2
