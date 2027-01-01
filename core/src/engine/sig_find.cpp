// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The finder of the signal identifier (sig_find.h).
#include "sig_find.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/specx/specx_measure.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace sigid {

namespace {

double lin(double db) { return std::pow(10.0, db / 10); }
double dB(double x) { return 10 * std::log10(std::max(1e-30, x)); }
size_t pow2At(size_t n) { size_t k = 1; while (k < n) k <<= 1; return k; }

// The mean of `values` exponential variables of mean 1 passes this with the probability of a normal variable passing z (Wilson and Hilferty's
// cube-root rule for chi-square; it errs on the high side for very few values)
double passLevel(double values, double z) { const double c = 1 / (9 * values), k = 1 - c + z * std::sqrt(c); return k * k * k; }
// and the other way round: how unlikely a mean is, as the z of a normal variable
double significance(double mean, double values) { const double c = 1 / (9 * values); return (std::cbrt(mean) - 1 + c) / std::sqrt(c); }

const double kZ = 6.2;            // about 3e-10 per tested average; a capture has 1e6 to 2e7 of them, neighbours far from independent
const double kZBurst = 7.0;       // the grid is tested at every time as well
const double kEnbw = 2.0;         // of the window, in bins: so many neighbouring bins are one independent value

struct Window {                   // Blackman-Harris: a strong signal must not leak over a weak one
    std::vector<float> w; double sum = 0, sum2 = 0;
    explicit Window(size_t n) : w(n) {
        for (size_t i = 0; i < n; i++) {
            const double t = 2 * math::kPi * i / n;
            w[i] = (float)(0.35875 - 0.48829 * std::cos(t) + 0.14128 * std::cos(2 * t) - 0.01168 * std::cos(3 * t));
            sum += w[i]; sum2 += (double)w[i] * w[i];
        }
    }
};

struct Span { long lo, hi; };     // bins, both ends included

// Power spectra of the capture, each value the power per sample (white noise of power p gives p in every bin), lowest frequency first
struct Fine { size_t N = 0, segs = 0; std::vector<float> p; };
struct Grid { size_t N = 0, T = 0; std::vector<float> p; const float* row(size_t t) const { return p.data() + t * N; } };

// Windowed power spectrum of one stretch, on split arrays (no copies in between). The halves of `out` come swapped: lowest frequency first.
struct PowerFft {
    size_t N; Window w; int lg = 0; std::vector<float> re, im;
    explicit PowerFft(size_t n) : N(n), w(n), re(n), im(n) { while (((size_t)1 << lg) < n) lg++; }
    void run(const cf32* x, float* __restrict out, float k, bool add) {
        const float* __restrict v = reinterpret_cast<const float*>(x);
        const float* __restrict h = w.w.data();
        float* __restrict r = re.data(); float* __restrict m = im.data();
        for (size_t i = 0; i < N; i++) { r[i] = v[2 * i] * h[i]; m[i] = v[2 * i + 1] * h[i]; }
        fftSplit(r, m, lg, false);
        for (int part = 0; part < 2; part++) {
            const float *a = r + (part ? 0 : N / 2), *b = m + (part ? 0 : N / 2);
            float* __restrict o = out + (part ? N / 2 : 0);
            if (add) for (size_t i = 0; i < N / 2; i++) o[i] += (a[i] * a[i] + b[i] * b[i]) * k;
            else for (size_t i = 0; i < N / 2; i++) o[i] = (a[i] * a[i] + b[i] * b[i]) * k;
        }
    }
};

Fine fineSpectrum(const cf32* x, size_t n, size_t N) {
    Fine f; f.N = N;
    const size_t full = (n - N) / (N / 2) + 1, budget = std::max<size_t>(8, n / N);   // half overlapped only while that is cheap
    f.segs = std::min(full, n <= ((size_t)1 << 19) ? full : budget);
    const double stride = f.segs > 1 ? (double)(n - N) / (f.segs - 1) : 0;
    PowerFft F(N);
    f.p.assign(N, 0.f);
    for (size_t s = 0; s < f.segs; s++) F.run(x + (size_t)(s * stride), f.p.data(), (float)(1 / (F.w.sum2 * f.segs)), true);
    return f;
}

Grid timeGrid(const cf32* x, size_t n, size_t N) {
    Grid g; g.N = N; g.T = n / N;
    g.p.resize(g.N * g.T);
    PowerFft F(N);
    for (size_t t = 0; t < g.T; t++) F.run(x + t * N, g.p.data() + t * N, (float)(1 / F.w.sum2), false);
    return g;
}

// The fine spectrum at a resolution R times coarser, as a transform of N / R samples with the same window would show it (in dB of a full-scale
// carrier, what specx::measure expects)
std::vector<float> coarseDb(const Fine& f, size_t R, double enbw) {
    const size_t M = f.N / R;
    std::vector<float> db(M);
    const double level = enbw / M;
    if (R == 1) { for (size_t i = 0; i < M; i++) db[i] = (float)dB(f.p[i] * level); return db; }
    const long H = (long)(3 * R);
    std::vector<float> k((size_t)(2 * H + 1));
    double s = 0;
    for (long j = -H; j <= H; j++) {   // the window's main lobe
        const double u = (double)j / R;
        auto sinc = [](double a) { return std::fabs(a) < 1e-9 ? 1.0 : std::sin(math::kPi * a) / (math::kPi * a); };
        const double a = 0.35875 * sinc(u) + 0.48829 / 2 * (sinc(u - 1) + sinc(u + 1)) + 0.14128 / 2 * (sinc(u - 2) + sinc(u + 2)) + 0.01168 / 2 * (sinc(u - 3) + sinc(u + 3));
        k[(size_t)(j + H)] = (float)(a * a); s += a * a;
    }
    for (float& v : k) v = (float)(v / s);
    for (size_t i = 0; i < M; i++) {
        const long c = (long)(i * R);
        float a = 0;
        if (c >= H && c + H < (long)f.N) { const float* q = f.p.data() + c - H; for (size_t j = 0; j < k.size(); j++) a += q[j] * k[j]; }
        else for (long j = -H; j <= H; j++) a += f.p[(size_t)((c + j + (long)f.N) % (long)f.N)] * k[(size_t)(j + H)];
        db[i] = (float)dB(a * level);
    }
    return db;
}

// The floor when a signal fills most of the span: the line through the lower half of the bins then lies in the signal. Looked for are flat
// stretches well below that line that reach an end of the span. A wide plateau in the very middle is the radio's own filter, not a signal.
void lowerFloor(const std::vector<float>& db, specx::Floor& fl) {
    const long N = (long)db.size(), M = 64, L = N / M;
    if (L < 8) return;
    std::vector<double> m((size_t)M);
    for (long k = 0; k < M; k++) {                                  // the median of a block: a line in it does not count
        std::vector<float> b(db.begin() + k * L, db.begin() + (k + 1) * L);
        std::nth_element(b.begin(), b.begin() + L / 2, b.end());
        m[(size_t)k] = b[(size_t)L / 2];
    }
    auto run = [&](long from, long dir, double& level) {            // blocks from this end on that stay flat
        double s = m[(size_t)from]; long c = 1;
        while (c < M && std::fabs(m[(size_t)(from + dir * c)] - s / c) < 0.7) { s += m[(size_t)(from + dir * c)]; c++; }
        level = s / c;
        return c;
    };
    double a = 0, b = 0;
    const long left = run(0, 1, a), right = run(M - 1, -1, b);
    const bool l = left >= 2 && left < M / 2 && a < fl.at((double)(left * L / 2)) - 1.2, r = right >= 2 && right < M / 2 && b < fl.at((double)(N - right * L / 2)) - 1.2;
    if (!l && !r) return;
    if (l && r && std::fabs(a - b) > 3) return;
    const double low = l && r ? (a * left + b * right) / (left + right) : l ? a : b;
    long up = 0, first = M, last = -1;
    for (long k = 0; k < M; k++) if (m[(size_t)k] > low + 1.5) { up++; first = std::min(first, k); last = k; }
    if (up > M * 85 / 100 && std::labs(first - (M - 1 - last)) <= 1) return;
    for (long k = 0; k < M; k++) if (m[(size_t)k] < low - 1.5) return;   // something lower still: not the floor
    fl.b = l && r ? (b - a) / (N - (left + right) * L / 2.0) : 0;
    fl.a = (l && r ? a - fl.b * left * L / 2 : low);
    double acc = 0; long c = 0;                                     // to the mean, as fitFloor does
    for (long k = 0; k < N; k++) { const double d = db[(size_t)k] - fl.at((double)k); if (((l && k < left * L) || (r && k >= N - right * L)) && d < 4) { acc += lin(d); c++; } }
    if (c) fl.a += dB(acc / c);
}

// What stands strongDb over the floor, each run widened to where the smoothed level meets the floor again: the skirts of a wide signal are below
// the limit at a modest SNR
std::vector<Span> strongRuns(const specx::SpecView& v, const specx::Floor& fl, double strongDb) {
    const long N = v.n;
    std::vector<float> sm((size_t)N);
    for (long i = 0; i < N; i++) {
        double a = 0; int c = 0;
        for (long k = std::max(0l, i - 3); k <= std::min(N - 1, i + 3); k++) { a += lin(v.db[k]); c++; }
        sm[(size_t)i] = (float)dB(a / c);
    }
    std::vector<Span> runs;
    for (const auto& m : specx::detect(v, strongDb, 3)) {
        if (!m.valid) continue;
        long lo = (long)std::floor(v.bin(m.loHz)), hi = (long)std::ceil(v.bin(m.hiHz));
        const long limit = std::max<long>(8, 2 * (hi - lo));
        long k = lo;
        while (k > 0 && lo - k < limit && sm[(size_t)(k - 1)] > fl.at((double)(k - 1)) + 2.5) k--;
        lo = k;
        k = hi;
        while (k + 1 < N && k - hi < limit && sm[(size_t)(k + 1)] > fl.at((double)(k + 1)) + 2.5) k++;
        runs.push_back({lo, k});
    }
    std::sort(runs.begin(), runs.end(), [](const Span& a, const Span& b) { return a.lo < b.lo; });
    return runs;
}

// The stretch [lo, lo + w) stands out in q: its true edges, where the smoothed level is back near the floor. A bin in `used` stops it.
Span grow(const std::vector<float>& q, double values, long lo0, long w, const std::vector<char>& used) {
    const long N = (long)q.size(), s = std::max(1l, w / 8);
    auto mean = [&](long a) { double m = 0; long c = 0; for (long i = std::max(0l, a); i < std::min(N, a + s); i++) { m += q[(size_t)i]; c++; } return c ? m / c : 0.0; };
    auto blocked = [&](long a) { for (long i = std::max(0l, a); i < std::min(N, a + s); i++) if (used[(size_t)i]) return true; return false; };
    double inside = 0; long c = 0;
    for (long i = lo0; i < lo0 + w; i++) if (!used[(size_t)i]) { inside += q[(size_t)i]; c++; }
    inside /= std::max(1l, c);
    const double edge = std::max(1 + 0.3 * (inside - 1), passLevel(values * std::max(1.0, s / kEnbw), 2));
    const long limit = 32 * w + s;
    long lo = lo0, hi = lo0 + w - 1;
    while (lo < hi && mean(lo) < edge) lo += s;                   // the average reached past the signal
    while (hi > lo && mean(hi - s + 1) < edge) hi -= s;
    for (long miss = 0, k = lo - s; k + s > 0 && lo - k < limit && miss < 3 && !blocked(k); k -= s) { if (mean(k) > edge) { lo = k; miss = 0; } else miss++; }
    for (long miss = 0, k = hi + 1; k < N && k - hi < limit && miss < 3 && !blocked(k); k += s) { if (mean(k) > edge) { hi = k + s - 1; miss = 0; } else miss++; }
    return {std::max(0l, lo), std::min(N - 1, hi)};
}

// Runs in q (power over the floor, 1 = noise; `values` independent values averaged in each bin) that noise does not make. Every average of
// 1, 2, 4 ... bins is tested; the least likely one is drawn first, out to where the level is back at the floor, and what it covers is not
// looked at again. used: the bins already explained.
std::vector<Span> weakRuns(const std::vector<float>& q, double values, std::vector<char>& used, double minLevel) {
    const long N = (long)q.size();
    std::vector<double> cum((size_t)N + 1, 0.0);
    std::vector<int> free((size_t)N + 1, 0);
    for (long i = 0; i < N; i++) { cum[(size_t)i + 1] = cum[(size_t)i] + (used[(size_t)i] ? 0 : q[(size_t)i]); free[(size_t)i + 1] = free[(size_t)i] + !used[(size_t)i]; }
    struct Hit { double z; long lo, w; };
    std::vector<Hit> hits;
    for (long w = 1; w <= N; w *= 2) {
        const double lvl = std::max(minLevel, passLevel(values * std::max(1.0, w / kEnbw), kZ));
        for (long i = 0; i + w <= N; i += std::max(1l, w / 2)) {
            const int c = free[(size_t)(i + w)] - free[(size_t)i];
            if (c * 4 < w * 3) continue;
            const double a = (cum[(size_t)(i + w)] - cum[(size_t)i]) / c;
            if (a > lvl) hits.push_back({significance(a, values * std::max(1.0, w / kEnbw)), i, w});
        }
    }
    std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.z > b.z; });
    std::vector<Span> out;
    for (const Hit& h : hits) {
        if (out.size() >= 64) break;
        bool taken = false;
        for (const Span& s : out) taken |= h.lo <= s.hi && h.lo + h.w - 1 >= s.lo;
        if (taken) continue;
        const Span g = grow(q, values, h.lo, h.w, used);
        const double inside = (cum[(size_t)(h.lo + h.w)] - cum[(size_t)h.lo]) / std::max(1, free[(size_t)(h.lo + h.w)] - free[(size_t)h.lo]);
        const long lo = g.lo, hi = g.hi;
        bool over = false;
        for (const Span& o : out) over |= lo <= o.hi && hi >= o.lo;
        if (over || hi < lo) continue;
        // the widest average spans neighbours too: cut where the level is back at the floor over a thirtieth of the width
        const long part = std::max(8l, (hi - lo + 1) / 32);
        auto keep = [&](long a, long b) { if ((a == lo && b == hi) || (b - a + 1 >= 2 * part && cum[(size_t)b + 1] - cum[(size_t)a] > (1 + 0.4 * (inside - 1)) * (b - a + 1))) out.push_back({a, b}); };
        long from = lo;
        if (hi - lo + 1 > 4 * part) for (long k = lo + part; k + 2 * part <= hi; k++) {
            if (used[(size_t)k]) continue;
            const int c = free[(size_t)(k + part)] - free[(size_t)k];
            const double m = (cum[(size_t)(k + part)] - cum[(size_t)k]) / std::max(1, c);
            if (m > 1 + 0.2 * (inside - 1) || c * 4 < part * 3) continue;
            keep(from, k - 1);
            from = k + part;
            k = from;
        }
        keep(from, hi);
    }
    for (const Span& s : out) for (long i = s.lo; i <= s.hi; i++) used[(size_t)i] = 1;
    return out;
}

// A short signal: its bins in the grid and the spectra in which it is on
struct Burst { Span f; std::vector<char> on; size_t nOn = 0; std::vector<float> q, a; bool timed = true; };   // q: its spectrum while on; a: its level in every spectrum of the grid

// The spectra in which bins [lo, hi] of the grid are up (ref: the quiet level of each bin)
std::vector<char> onTimes(const Grid& g, const std::vector<float>& ref, long lo, long hi, double level, size_t& count) {
    std::vector<char> on(g.T, 0);
    double r = 0;
    for (long i = lo; i <= hi; i++) r += ref[(size_t)i];
    count = 0;
    for (size_t t = 0; t < g.T; t++) {
        const float* p = g.row(t);
        float a = 0;
        for (long i = lo; i <= hi; i++) a += p[i];
        if (a > level * r) { on[t] = 1; count++; }
    }
    return on;
}

// The level of each bin while nothing is sent: the mean without the values far above it, not below the floor of the span
std::vector<float> quietLevel(const Grid& g, const specx::Floor& fl, double R, double toPower) {
    std::vector<float> ref(g.N), sum(g.N, 0.f), cnt(g.N), lim(g.N);
    const size_t step = std::max<size_t>(1, g.T / 1000), rows = (g.T + step - 1) / step;   // a thousand spectra tell it
    for (size_t t = 0; t < g.T; t += step) { const float* p = g.row(t); for (size_t i = 0; i < g.N; i++) sum[i] += p[i]; }
    for (size_t i = 0; i < g.N; i++) ref[i] = sum[i] / rows;
    const std::vector<float> all = ref;
    for (int it = 0; it < 2; it++) {
        for (size_t i = 0; i < g.N; i++) { lim[i] = 3 * ref[i]; sum[i] = 0; cnt[i] = 0; }
        for (size_t t = 0; t < g.T; t += step) { const float* p = g.row(t); for (size_t i = 0; i < g.N; i++) { const float in = p[i] < lim[i] ? 1.f : 0.f; sum[i] += in * p[i]; cnt[i] += in; } }
        for (size_t i = 0; i < g.N; i++) ref[i] = std::min(all[i], sum[i] / std::max(1.f, cnt[i]) / 0.843f);   // 0.843: what the cut at 3 takes off the mean of noise
    }
    for (size_t i = 0; i < g.N; i++) ref[i] = std::max(ref[i], (float)(lin(fl.at((i + 0.5) * R)) * toPower));
    return ref;
}

std::vector<Burst> bursts(const Grid& g, const std::vector<float>& ref, std::vector<char>& used, double minLevel) {
    struct Hit { double z; long lo, w; double level; size_t len; };
    std::vector<Hit> hits;
    const long N = (long)g.N;
    std::vector<float> a(g.N * g.T), inv(g.N), sum(g.N);
    for (size_t i = 0; i < g.N; i++) inv[i] = used[i] ? 0.f : 1 / ref[i];
    // the highest value at every place: single bins, then 4, 16 ... bins at steps of half their width (the time is looked up later, for the few that count)
    std::vector<std::vector<float>> best;
    for (long w = 1; w <= N; w *= 4) best.emplace_back((size_t)(w == 1 ? N : 2 * N / w - 1));
    size_t rows = g.T;
    for (size_t len = 1; rows >= 4; len *= 2, rows /= 2) {        // 1, 2, 4 ... spectra together
        for (auto& b : best) std::fill(b.begin(), b.end(), 0.f);
        for (size_t t = 0; t < rows; t++) {
            float* __restrict p = a.data() + t * g.N;
            if (len == 1) { const float* r = g.row(t); for (long i = 0; i < N; i++) p[i] = r[i] * inv[(size_t)i]; }
            float* __restrict m = best[0].data();
            for (long i = 0; i < N; i++) m[i] = p[i] > m[i] ? p[i] : m[i];
            float* c = sum.data();                                  // sums of half a width, from those of a quarter of it
            for (long j = 0; j < N / 2; j++) c[j] = p[2 * j] + p[2 * j + 1];
            size_t k = 1;
            for (long w = 4; w <= N; w *= 4, k++) {
                if (w > 4) for (long j = 0; j < 2 * N / w; j++) c[j] = c[4 * j] + c[4 * j + 1] + c[4 * j + 2] + c[4 * j + 3];
                float* __restrict b = best[k].data();
                const long e = (long)best[k].size();
                for (long j = 0; j < e; j++) { const float v = c[j] + c[j + 1]; b[j] = v > b[j] ? v : b[j]; }
            }
            if (t & 1) {                                            // two and two for the next round
                const float* q = p - g.N; float* o = a.data() + t / 2 * g.N;
                for (long i = 0; i < N; i++) o[i] = q[i] + p[i];
            }
        }
        size_t k = 0;
        for (long w = 1; w <= N; w *= 4, k++) {
            const double values = (double)len * std::max(1.0, w / kEnbw), lvl = std::max(minLevel, passLevel(values, kZBurst));
            for (size_t j = 0; j < best[k].size(); j++) {
                const double h = best[k][j] / ((double)w * len);
                if (h > lvl) hits.push_back({significance(h, values), (long)j * std::max(1l, w / 2), w, h, len});
            }
        }
    }
    auto when = [&](const Hit& h) {                                 // in which stretch of len spectra it is highest
        size_t at = 0; float top = -1;
        for (size_t t = 0; (t + 1) * h.len <= g.T; t++) {
            float v = 0;
            for (size_t r = t * h.len; r < (t + 1) * h.len; r++) { const float* p = g.row(r); for (long i = h.lo; i < h.lo + h.w; i++) v += p[i] * inv[(size_t)i]; }
            if (v > top) { top = v; at = t; }
        }
        return at;
    };
    std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.z > b.z; });
    std::vector<Burst> out;
    for (const Hit& h : hits) {
        if (out.size() >= 32) break;
        bool taken = false;
        for (long i = h.lo; i < h.lo + h.w && !taken; i++) taken = used[(size_t)i];
        if (taken) continue;
        if (h.len * 4 > g.T) { for (long i = h.lo; i < h.lo + h.w; i++) used[(size_t)i] = 1; continue; }   // seen best over most of the capture: not a burst
        Burst b;
        b.on = onTimes(g, ref, h.lo, h.lo + h.w - 1, std::max(1 + 0.35 * (h.level - 1), passLevel(std::max(1.0, h.w / kEnbw), 4)), b.nOn);
        const bool none = b.nOn == 0;                              // too weak in a single spectrum: the whole stretch
        if (none) { const size_t at = when(h); for (size_t t = at * h.len; t < (at + 1) * h.len; t++) { b.on[t] = 1; b.nOn++; } }
        b.q.assign(g.N, 0.f);
        for (size_t t = 0; t < g.T; t++) if (b.on[t]) { const float* p = g.row(t); for (size_t i = 0; i < g.N; i++) b.q[i] += p[i]; }
        for (size_t i = 0; i < g.N; i++) b.q[i] /= ref[i] * b.nOn;
        b.f = grow(b.q, (double)b.nOn, h.lo, h.w, used);
        for (long i = b.f.lo; i <= b.f.hi; i++) used[(size_t)i] = 1;
        if (b.f.hi - b.f.lo + 1 > 0.9 * N) continue;              // the whole span up at once: a click, a gain step
        out.push_back(std::move(b));
    }
    return out;
}

// The level of a piece over the floor in every spectrum
std::vector<float> profile(const Grid& g, double floorLevel, Span f) {
    std::vector<float> a(g.T);
    const float k = (float)(1 / (floorLevel * (f.hi - f.lo + 1)));
    for (size_t t = 0; t < g.T; t++) { const float* p = g.row(t); float s = 0; for (long i = f.lo; i <= f.hi; i++) s += p[i]; a[t] = s * k; }
    return a;
}

// When a piece of the mean spectrum is on: false when it is on all the time (or too weak in one spectrum to tell)
bool timing(Burst& b) {
    const std::vector<float>& a = b.a;
    const size_t T = a.size();
    std::vector<float> o = a;
    std::nth_element(o.begin(), o.begin() + (long)(T - 1 - T / 50), o.end());
    const double top = o[T - 1 - T / 50], values = std::max(1.0, (b.f.hi - b.f.lo + 1) / kEnbw), lvl = std::max(1 + 0.25 * (top - 1), passLevel(values, 2.5));
    if (top < 1.5 * lvl) return false;
    b.on.assign(T, 0); b.nOn = 0;
    for (size_t t = 0; t < T; t++) if (a[t] > lvl) { b.on[t] = 1; b.nOn++; }
    return b.nOn < T * 0.8;
}

// How the levels of two pieces go together in time, -1 to 1
double together(const std::vector<float>& a, const std::vector<float>& b) {
    double ma = 0, mb = 0, aa = 0, bb = 0, ab = 0;
    const size_t T = a.size();
    for (size_t t = 0; t < T; t++) { ma += a[t]; mb += b[t]; }
    ma /= T; mb /= T;
    for (size_t t = 0; t < T; t++) { const double x = a[t] - ma, y = b[t] - mb; aa += x * x; bb += y * y; ab += x * y; }
    return ab / std::sqrt(std::max(1e-30, aa * bb));
}

// The same for the times in which at least one of the two is up: the tones of a signal that is itself on and off
double whileOn(const std::vector<float>& a, const std::vector<float>& b) {
    std::vector<float> s(a.size());
    for (size_t t = 0; t < s.size(); t++) s[t] = a[t] + b[t];
    std::vector<float> o = s;
    std::nth_element(o.begin(), o.begin() + (long)(o.size() * 49 / 50), o.end());
    const float lvl = 2 + 0.4f * (o[o.size() * 49 / 50] - 2);
    std::vector<float> x, y;
    for (size_t t = 0; t < s.size(); t++) if (s[t] > lvl) { x.push_back(a[t]); y.push_back(b[t]); }
    return x.size() < 100 ? 0 : together(x, y);
}

// How surely b is there only while x is on (as the z of a normal variable; 0 when a good part of it is there without x)
double onlyWith(const Burst& x, const std::vector<float>& b) {
    double on = 0, off = 0, sq = 0;
    const size_t T = b.size(), nOff = T - x.nOn;
    if (x.nOn < 2 || nOff < 8) return 0;
    for (size_t t = 0; t < T; t++) if (x.on[t]) on += b[t]; else { off += b[t]; sq += (double)b[t] * b[t]; }
    on /= (double)x.nOn; off /= (double)nOff;
    const double sd = std::sqrt(std::max(1e-12, sq / nOff - off * off));
    if (off - 1 > 0.3 * (on - 1)) return 0;
    return (on - off) / (sd * std::sqrt(1.0 / x.nOn + 1.0 / nOff));
}

// How the levels of two bands go together in time (-1 to 1, 0 when they do not surely), at a resolution that keeps them apart: `gapHz` lies
// between them. a, b: in bins of a spectrum of Nf.
double bandsTogether(const cf32* x, size_t n, double fs, size_t Nf, Span a, Span b, double gapHz) {
    const size_t L = std::clamp<size_t>(pow2At((size_t)std::ceil(4 * fs / gapHz)), 256, Nf), rows = std::min<size_t>(n / L, 96);
    if (rows < 24) return 0;
    PowerFft F(L);
    std::vector<float> p(L), u(rows), v(rows);
    auto sum = [&](Span f) {
        const long per = (long)(Nf / L), lo = f.lo / per, hi = std::max(lo, f.hi / per);   // both powers of two (and no product: long has 32 bits on Windows)
        float c = 0;
        for (long i = lo; i <= hi; i++) c += p[(size_t)i];
        return c;
    };
    const double step = (double)(n - L) / (rows - 1);
    for (size_t t = 0; t < rows; t++) { F.run(x + (size_t)(t * step), p.data(), 1.f, false); u[t] = sum(a); v[t] = sum(b); }
    const double r = together(u, v);
    return std::fabs(r) > 0.4 && std::fabs(r) * std::sqrt((double)rows) > 5 ? r : 0;
}

// A strong run of the channel-wide spectrum can hold a second, much weaker signal: that spectrum shows both in one piece when they are closer
// than its resolution, and its rules join what lies near a strong one. The fine spectrum (cum: its running sum) tells them apart. From the core (all within 10 dB of
// the highest) outwards: what rises again out of a valley, across a gap wider than those within the core and
// than a third of it (a null between the lobes of one signal is narrow), is another signal, unless it has its
// like on the other side (sidebands, the lines of a tone) or goes up and down with the core (speech, keying, splatter).
// Returns where the run ends on both sides, in the middle of those valleys; the ends given when there is nothing to part.
Span partNeighbours(const cf32* x, size_t n, double fs, const std::vector<double>& cum, double values, Span r) {
    const long Nf = (long)cum.size() - 1, W = r.hi - r.lo + 1, s = std::max(1l, W / 64);
    if (W < 16) return r;
    auto mean = [&](long i) { const long a = std::max(0l, i - s / 2), b = std::min(Nf, i - s / 2 + s); return (float)((cum[(size_t)b] - cum[(size_t)a]) / (b - a)); };   // of s bins around i
    std::vector<float> sm((size_t)W);
    for (long i = 0; i < W; i++) sm[(size_t)i] = mean(r.lo + i);
    const float top = *std::max_element(sm.begin(), sm.end());
    long c0 = 0, c1 = W - 1;
    while (sm[(size_t)c0] < 0.1f * top) c0++;
    while (sm[(size_t)c1] < 0.1f * top) c1--;
    const double v = values * std::max(1.0, s / kEnbw), rise = std::max(4.0, passLevel(v, kZ) / std::max(0.3, passLevel(v, -3)));
    const double mid = 0.5 * (c0 + c1);
    Span out = r;
    for (int dir : {-1, 1}) {
        const long from = dir < 0 ? c0 : c1, end = dir < 0 ? -1 : W;
        double low = sm[(size_t)from];
        for (long k = from; k != end; k += dir) {
            const double a = sm[(size_t)k];
            low = std::min(low, a);
            if (a < rise * low) continue;
            double peak = a;                                        // the hump: up to where the level is back in the valley
            long reach = k;
            for (long j = k; j != end && sm[(size_t)j] > 2 * low; j += dir) { peak = std::max<double>(peak, sm[(size_t)j]); reach = j; }
            const double level = std::sqrt(low * peak);
            long g0 = k, g1, wide = 0, in = 0;                      // the gap before it, and the widest one within the core
            while (g0 != from && sm[(size_t)g0] > level) g0 -= dir;
            g1 = g0;
            while (g1 != from && sm[(size_t)g1] <= level) g1 -= dir;
            const long gap = std::labs(g0 - g1);
            for (long j = c0; j <= c1; j++) { in = sm[(size_t)j] <= level ? in + 1 : 0; wide = std::max(wide, in); }
            const double at = 0.5 * (k + reach), half = 0.5 * std::labs(reach - k) + 0.1 * std::fabs(at - mid) + 2 * s, m = 2 * mid - at;
            bool other = false;
            for (long j = std::max(0l, r.lo + (long)(m - half)); j <= std::min(Nf - 1, r.lo + (long)(m + half)); j++) other |= mean(j) * 6 > peak;
            const Span hump = {r.lo + std::min(k, reach), r.lo + std::max(k, reach)};
            if (!other && gap > 1.5 * wide && gap >= std::max(3l, (c1 - c0) / 3) && bandsTogether(x, n, fs, (size_t)Nf, {r.lo + c0, r.lo + c1}, hump, gap * fs / Nf) == 0) {
                (dir < 0 ? out.lo : out.hi) = r.lo + (g0 + g1) / 2;
                break;
            }
            k = reach; low = sm[(size_t)reach];
        }
    }
    return out;
}

// One found piece: its band in bins of the fine spectrum and its mean level over the floor there
struct Piece { long lo, hi; double level; bool strong; int burst; int time = -1; };   // burst, time: in the list of bursts (its spectrum; when it is on)

// Two pieces with a cut between them (partNeighbours) are two signals
bool parted(const std::vector<long>& cuts, const Piece& a, const Piece& b) {
    const long x = a.lo + a.hi, y = b.lo + b.hi;
    return std::any_of(cuts.begin(), cuts.end(), [&](long c) { return std::min(x, y) < 2 * c && std::max(x, y) > 2 * c; });
}

// Pieces of one signal are joined: (a) the level between two pieces does not come back to the floor; (b) they are on and off at the same times;
// (c) two alike lie at the same distance on both sides of a different one (sidebands, tones around a carrier). Two alike beside each other with
// the floor between them are two signals. (d) and (e): evidenceJoin.
void joinPieces(std::vector<Piece>& p, const std::vector<float>& q, double values, const std::vector<Burst>& bs, const std::vector<long>& cuts) {
    std::vector<double> cum(q.size() + 1, 0.0);
    for (size_t i = 0; i < q.size(); i++) cum[i + 1] = cum[i] + q[i];
    auto level = [&](long a, long b) { return (cum[(size_t)b + 1] - cum[(size_t)a]) / (b - a + 1); };
    auto merge = [&](size_t i, size_t j) {                        // j > i, everything between them goes in
        for (size_t k = i + 1; k <= j; k++) { p[i].hi = std::max(p[i].hi, p[k].hi); p[i].strong |= p[k].strong; if (p[k].burst < 0) p[i].burst = -1; if (p[i].time < 0) p[i].time = p[k].time; }
        p[i].level = level(p[i].lo, p[i].hi);
        p.erase(p.begin() + (long)i + 1, p.begin() + (long)j + 1);
    };
    std::sort(p.begin(), p.end(), [](const Piece& a, const Piece& b) { return a.lo < b.lo; });
    for (bool again = true; again;) {
        again = false;
        // many weak pieces side by side: a signal so wide that the floor was laid through it; what is between them is above the true floor too
        const bool crumbs = std::count_if(p.begin(), p.end(), [](const Piece& a) { return a.burst < 0 && a.level < 4; }) >= 4;
        for (size_t i = 0; i + 1 < p.size() && !again; i++) {
            const Piece &a = p[i], &b = p[i + 1];
            const long wa = a.hi - a.lo + 1, wb = b.hi - b.lo + 1, gap = b.lo - a.hi - 1;
            const double less = std::min(a.level, b.level);
            if (parted(cuts, a, b)) continue;
            bool one = gap <= 0;
            if (!one && a.burst < 0 && b.burst < 0) {
                const long part = std::max(1l, std::min(gap, std::max(gap / 16, std::min(std::min(wa, wb) / 4, (b.hi - a.lo) / 32))));
                double least = std::max(1 + 0.4 * (less - 1), passLevel(values * std::max(1.0, part / kEnbw), 3));
                if (crumbs && a.level < 4 && b.level < 4) least = std::min(least, 1.25);
                one = true;
                for (long k = a.hi + 1; k + part <= b.lo && one; k += part) one = level(k, k + part - 1) > least;
            }
            if (!one && a.time >= 0 && b.time >= 0 && gap <= 2 * (wa + wb)) {
                const Burst &x = bs[(size_t)a.time], &y = bs[(size_t)b.time];
                size_t both = 0;
                if (x.timed && y.timed)
                for (size_t t = 0; t < x.on.size(); t++) both += x.on[t] && y.on[t];
                one = both >= 4 && both > 0.7 * (x.nOn + y.nOn - both);
            }
            if (one) { merge(i, i + 1); again = true; }
        }
        for (size_t i = 0; i + 2 < p.size() && !again; i++) {
            const Piece &a = p[i], &c = p[i + 1], &b = p[i + 2];
            const long wa = a.hi - a.lo + 1, wb = b.hi - b.lo + 1, wc = c.hi - c.lo + 1, g1 = c.lo - a.hi, g2 = b.lo - c.hi;
            const bool alike = std::fabs(dB(a.level / b.level)) < 2 && std::min(wa, wb) > 0.7 * std::max(wa, wb) && std::labs(g1 - g2) <= 2 + std::max(wa, wb) / 5;
            const bool other = std::fabs(dB(c.level / a.level)) > 6 || wc > 2 * wa || wa > 2 * wc;
            if (alike && other && std::max(g1, g2) <= wa + wc && !parted(cuts, a, b)) { merge(i, i + 2); again = true; }
        }
    }
}

// The bursts of one sender that changes the channel: the same level and length, never two at once
bool hops(const Burst& x, const Burst& y) {
    if (!x.timed || !y.timed || !x.nOn || !y.nOn) return false;
    double lx = 0, ly = 0;
    size_t both = 0, rx = 0, ry = 0;
    for (size_t t = 0; t < x.on.size(); t++) {
        if (x.on[t]) { lx += x.a[t]; rx += !t || !x.on[t - 1]; }
        if (y.on[t]) { ly += y.a[t]; ry += !t || !y.on[t - 1]; }
        both += x.on[t] && y.on[t];
    }
    const double a = (double)x.nOn / rx, b = (double)y.nOn / ry;    // spectra per burst
    return rx + ry >= 3 && both * 10 <= std::min(x.nOn, y.nOn) && std::fabs(dB(lx / x.nOn / (ly / y.nOn))) < 2 && std::fabs(a - b) <= std::max(1.0, 0.3 * std::max(a, b));
}

// (d) Two of the same level and width: one is up exactly while the other is down (the tones of a keyed signal), or both rise and fall together.
// Or the hops of one sender.
// (e) A weak one that is there only while a much stronger one is on, or one of a pair at the same distance on both sides of a much stronger one:
// the skirts and lines of that signal.
void evidenceJoin(std::vector<Piece>& p, const std::vector<Burst>& bs, double grid, const std::vector<long>& cuts) {
    for (bool again = true; again && p.size() > 1;) {
        again = false;
        std::sort(p.begin(), p.end(), [](const Piece& a, const Piece& b) { return a.lo < b.lo; });
        auto put = [&](size_t i, size_t j) {                        // everything from i to j is one; it keeps the timing of its strongest part
            size_t m = i;
            for (size_t k = i; k <= j; k++) if (p[k].level * (p[k].hi - p[k].lo + 1) > p[m].level * (p[m].hi - p[m].lo + 1)) m = k;
            Piece o = p[m];
            for (size_t k = i; k <= j; k++) { o.lo = std::min(o.lo, p[k].lo); o.hi = std::max(o.hi, p[k].hi); o.strong |= p[k].strong; if (p[k].burst < 0) o.burst = -1; }
            p[i] = o;
            p.erase(p.begin() + (long)i + 1, p.begin() + (long)j + 1);
            again = true;
        };
        for (size_t i = 0; i < p.size() && !again; i++) for (size_t j = i + 1; j < p.size() && !again; j++) {
            if (p[i].time < 0 || p[j].time < 0 || parted(cuts, p[i], p[j])) continue;
            const Burst &x = bs[(size_t)p[i].time], &y = bs[(size_t)p[j].time];
            const double wa = p[i].hi - p[i].lo + 1, wb = p[j].hi - p[j].lo + 1, gap = p[j].lo - p[i].hi, d = std::fabs(dB((p[i].level - 1) / std::max(1e-3, p[j].level - 1)));
            if (gap > 12 * std::max({wa, wb, grid})) continue;
            const double r = together(x.a, y.a), z = std::fabs(r) * std::sqrt((double)x.a.size());
            bool clear = true;                                      // nothing stronger of its own between them
            for (size_t k = i + 1; k < j; k++) clear &= p[k].level < std::max(p[i].level, p[j].level);
            if (!clear) continue;
            if (d < 3 && std::min(wa, wb) > 0.4 * std::max(wa, wb) && ((r < -0.3 && z > 7) || whileOn(x.a, y.a) < -0.7)) put(i, j);
            else if (z > 7 && ((r > 0.6 && gap < 4 * std::max({wa, wb, grid})) || (r > 0.35 && z > 12 && gap < std::max(0.5 * std::max(wa, wb), 2 * grid)))) put(i, j);
            else if (gap < 6 * std::max({wa, wb, grid}) && std::min(wa, wb) > 0.5 * std::max(wa, wb) && hops(x, y)) put(i, j);
        }
        for (size_t i = 0; i < p.size() && !again; i++) for (size_t j = 0; j < p.size() && !again; j++) {   // j: the strong one
            if (i == j || p[i].time < 0 || p[j].time < 0 || parted(cuts, p[i], p[j])) continue;
            const Burst &x = bs[(size_t)p[j].time], &y = bs[(size_t)p[i].time];
            const double apart = std::max(p[i].lo - p[j].hi, p[j].lo - p[i].hi), w = std::max((double)(p[j].hi - p[j].lo + 1), grid);
            const double top = *std::max_element(x.a.begin(), x.a.end());
            // never the one with more power of the two: after a join the timing can be that of a small part of it, and a faint burst took a strong signal away
            if ((p[i].level - 1) * (p[i].hi - p[i].lo + 1) >= (p[j].level - 1) * (p[j].hi - p[j].lo + 1)) continue;
            if (x.timed && apart < 12 * w && top * (x.f.hi - x.f.lo + 1) > 4 * *std::max_element(y.a.begin(), y.a.end()) * (y.f.hi - y.f.lo + 1) && onlyWith(x, y.a) > 4) { p.erase(p.begin() + (long)i); again = true; }
        }
        for (size_t i = 0; i + 1 < p.size() && !again; i++) {       // a thin weak one at the foot of a wide one: where its skirt meets the floor
            const double wa = p[i].hi - p[i].lo + 1, wb = p[i + 1].hi - p[i + 1].lo + 1, gap = p[i + 1].lo - p[i].hi;
            const Piece &big = wa > wb ? p[i] : p[i + 1], &thin = wa > wb ? p[i + 1] : p[i];
            if (std::min(wa, wb) < 0.12 * std::max(wa, wb) && gap < 0.1 * std::max(wa, wb) && thin.level - 1 < 0.8 * (big.level - 1) && !parted(cuts, big, thin)) put(i, i + 1);
        }
        for (size_t c = 1; c + 1 < p.size() && !again; c++) for (size_t i = 0; i < c && !again; i++) for (size_t j = c + 1; j < p.size() && !again; j++) {
            const double mid = 0.5 * (p[c].lo + p[c].hi), l = mid - 0.5 * (p[i].lo + p[i].hi), r = 0.5 * (p[j].lo + p[j].hi) - mid, wc = p[c].hi - p[c].lo + 1;
            const double wa = p[i].hi - p[i].lo + 1, wb = p[j].hi - p[j].lo + 1;
            if (p[c].level * wc < 4 * std::max(p[i].level * wa, p[j].level * wb) || p[c].level < std::max(p[i].level, p[j].level) || std::fabs(dB(p[i].level / p[j].level)) > 2.5 || std::min(wa, wb) < 0.5 * std::max(wa, wb)) continue;
            if (std::fabs(l - r) > std::min(0.03 * (l + r), 4 + 0.25 * wc + 0.25 * std::max(wa, wb)) || l > 100 * std::max(wc, grid / 4)) continue;
            bool clear = !parted(cuts, p[i], p[j]);
            for (size_t k = i + 1; k < j; k++) clear &= k == c || p[k].level * 4 < p[c].level;
            if (clear) put(i, j);
        }
    }
}

} // namespace

std::vector<Region> detectRegions(const cf32* x, size_t n, double fs, double strongDb) {
    std::vector<Region> out;
    if (!x || n < 4096 || !(fs > 0 && fs < 1e12)) return out;
    n = std::min<size_t>(n, (size_t)4 << 20);
    size_t N = std::max<size_t>(4096, std::min<size_t>(pow2At((size_t)std::ceil(fs / 2000.0)), 65536));   // the channel resolution
    while (N > 1024 && N * 8 > n) N >>= 1;
    size_t Nf = std::max(N, std::min<size_t>(pow2At((size_t)std::ceil(fs / 40.0)), (size_t)1 << 17));      // the fine one
    while (Nf > N && Nf * 16 > n) Nf >>= 1;
    const size_t R = Nf / N;
    const Fine fine = fineSpectrum(x, n, Nf);
    const Window wn(N);
    const double enbw = wn.sum2 * N / (wn.sum * wn.sum);
    const std::vector<float> db = coarseDb(fine, R, enbw);
    specx::SpecView v;
    v.db = db.data(); v.n = (int)N; v.binHz = fs / N; v.f0Hz = -fs / 2; v.enbw = enbw;
    specx::Floor fl = specx::fitFloor(v);
    lowerFloor(db, fl);
    // 1. the strong ones; lines up to 1.5 kHz apart are one signal (a tone-modulated FM carrier is a comb), and so are parts an eighth of their
    // width apart, but not two wide ones of the same width with the floor between them: those are two channels
    std::vector<Span> strong;
    for (Span r : strongRuns(v, fl, strongDb)) {
        const long little = std::max<long>(4, (long)(1500.0 / v.binHz));
        bool one = false;
        if (!strong.empty()) {
            Span& p = strong.back();
            one = r.lo <= p.hi + std::max(little, (p.hi - p.lo) / 8);
            // the longest stretch at the floor between their middles (the runs have a margin and may overlap)
            long from = 0, len = 0, k0 = -1;
            const long a = (p.lo + p.hi) / 2, b = (r.lo + r.hi) / 2;
            for (long k = a; one && k <= b; k++) {
                if (db[(size_t)k] < fl.at((double)k) + 2.5) { if (k0 < 0) k0 = k; if (k - k0 + 1 > len) { from = k0; len = k - k0 + 1; } }
                else k0 = -1;
            }
            const long wp = from - p.lo, wr = r.hi - (from + len) + 1;
            auto mean = [&](long lo, long hi) { double m = 0; for (long k = lo; k <= hi; k++) m += db[(size_t)k]; return m / std::max(1l, hi - lo + 1); };
            if (one && len > little && std::min(wp, wr) > 2 * len && (std::min(wp, wr) > 0.7 * std::max(wp, wr) || std::fabs(mean(p.lo + wp / 4, from - 1 - wp / 4) - mean(from + len + wr / 4, r.hi - wr / 4)) < 1)) { one = false; p.hi = from - 1; r.lo = from + len; }
        }
        if (one) strong.back().hi = std::max(strong.back().hi, r.hi);
        else strong.push_back(r);
    }
    const double toFine = N / enbw;                                 // a level of v as power per sample
    specx::SpecView vf;                                             // the fine spectrum, over the floor
    std::vector<float> dbf(Nf);
    vf.n = (int)Nf; vf.binHz = fs / Nf; vf.f0Hz = -fs / 2; vf.enbw = enbw;
    auto add = [&](const specx::SpecView& w, double lo, double hi, double duty, const specx::Floor* f) {
        const specx::Measure m = specx::measure(w, lo, hi, f);
        if (!m.valid) return false;
        Region g;
        g.loHz = lo; g.hiHz = hi; g.centreHz = m.obwHz > 0 ? m.obwCentreHz : m.centreHz;
        g.bwHz = m.obwHz > 0 ? m.obwHz : m.bw3Hz; g.snrDb = m.snrDb;
        // measure() smooths over 1/48 of the stretch it is given. The skirts of a very clean signal reach far, and then that is wider than the signal (10 kHz
        // of DRM without noise around it read 41 kHz at 2.4 Msps): measured again close by.
        double at = lo, to = hi;
        for (int i = 0; i < 4 && (to - at) / w.binHz >= 192 && to - at > 8 * g.bwHz; i++) {
            at = std::max(lo, g.centreHz - 2 * g.bwHz); to = std::min(hi, g.centreHz + 2 * g.bwHz);
            const specx::Measure c = specx::measure(w, at, to, f ? f : &fl);
            if (!c.valid || !(c.obwHz > 0)) break;
            g.bwHz = c.obwHz; g.centreHz = c.obwCentreHz;
        }
        if (w.n == vf.n && R > 1) { const specx::Measure c = specx::measure(v, lo, hi, &fl); if (c.valid) g.snrDb = std::min(g.snrDb, c.snrDb); }   // all in the same terms: a line gains with every finer resolution
        g.powerDb = m.powerDb + dB(duty) + (f ? fl.at(v.bin(0.5 * (lo + hi))) + dB(toFine) : 0);   // with a floor given the spectrum is relative to it
        // the radio's own DC spike (the offset of a zero-IF or 8-bit converter, the LO leaking in: an RTL-SDR, a HackRF): a line one or two bins wide
        // exactly on the centre. It was listed as a signal, and as the strongest one in a quiet span it was what "identify the strongest" measured
        // (an unmodulated carrier). A real carrier tuned onto the very centre is still identified when it is clicked (regionAt falls back to the click).
        if (std::fabs(g.centreHz) <= 2 * v.binHz && g.bwHz <= 3 * v.binHz) return true;
        out.push_back(g);
        return true;
    };
    std::vector<float> q(Nf);
    for (size_t i = 0; i < Nf; i++) q[i] = fine.p[i];
    for (size_t k = 0; k < N; k++) { const float g = (float)(1 / (lin(fl.at(k + 0.5)) * toFine)); for (size_t i = k * R; i < (k + 1) * R; i++) q[i] *= g; }
    std::vector<char> used(Nf, 0);
    auto cover = [&](double lo, double hi, double guard) {
        const long a = (long)std::floor((lo - guard + fs / 2) / fs * Nf), b = (long)std::ceil((hi + guard + fs / 2) / fs * Nf);
        for (long i = std::max(0l, a); i <= std::min((long)Nf - 1, b); i++) used[(size_t)i] = 1;
    };
    std::vector<double> cum(Nf + 1, 0.0);
    for (size_t i = 0; i < Nf; i++) cum[i + 1] = cum[i] + q[i];
    std::vector<Span> body;                                         // the strong ones in bins of the fine spectrum, without the neighbours in them
    std::vector<long> cuts;
    for (const Span& r : strong) {
        const long guard = (long)std::ceil(std::max(4.0, 0.15 * (r.hi - r.lo)) * R), last = (long)Nf - 1;
        Span b = {r.lo * (long)R, std::min(last, r.hi * (long)R)};
        const Span all = {std::max(0l, b.lo - guard), std::min(last, b.hi + guard)}, own = partNeighbours(x, n, fs, cum, (double)fine.segs, all);
        if (own.lo > all.lo) { cuts.push_back(own.lo); b.lo = std::max(b.lo, own.lo); }
        if (own.hi < all.hi) { cuts.push_back(own.hi); b.hi = std::min(b.hi, own.hi); }
        for (long i = own.lo; i <= own.hi; i++) used[(size_t)i] = 1;
        body.push_back(b);
    }
    cover(0, 0, 3 * fs / Nf);
    vf.db = dbf.data();
    specx::Floor flat; flat.a = dB(enbw / Nf); flat.b = 0;
    std::vector<Piece> pieces;
    auto piece = [&](long lo, long hi, bool st, int burst) { lo = std::clamp(lo, 0l, (long)Nf - 1); hi = std::clamp(hi, lo, (long)Nf - 1); pieces.push_back({lo, hi, (cum[(size_t)hi + 1] - cum[(size_t)lo]) / (hi - lo + 1), st, burst}); };
    for (const Span& r : body) piece(r.lo, r.hi, true, -1);
    // 2. bursts, before the fine spectrum shows them as a comb of weak lines
    const size_t Ng = std::max<size_t>(256, std::min<size_t>(pow2At((size_t)std::ceil(fs / 2000.0)), 1024)), Q = Nf / Ng;
    const Grid grid = timeGrid(x, n, Ng);
    std::vector<char> usedG(Ng, 0);
    for (const Piece& p : pieces) {
        const long guard = 2 + (p.hi - p.lo) / (2 * (long)Q);       // speech moves the skirts of a strong signal: no bursts there
        for (long i = std::max(0l, p.lo / (long)Q - guard); i <= std::min((long)Ng - 1, p.hi / (long)Q + guard); i++) usedG[(size_t)i] = 1;
    }
    for (long i = -2; i <= 2; i++) usedG[(size_t)((long)Ng / 2 + i)] = 1;
    std::vector<Burst> bs = bursts(grid, quietLevel(grid, fl, (double)N / Ng, toFine), usedG, lin(strongDb / 2.5));
    for (size_t i = 0; i < bs.size(); i++) {
        piece(bs[i].f.lo * (long)Q - (long)Q / 2, bs[i].f.hi * (long)Q + (long)Q / 2, false, (int)i);
        pieces.back().time = (int)i;
        const double w = (bs[i].f.hi - bs[i].f.lo + 1) * fs / Ng;
        cover(vf.freq((double)pieces.back().lo), vf.freq((double)pieces.back().hi), std::max(fs / Ng, 0.15 * w));
    }
    // 3. what is left of the fine spectrum
    for (const Span& r : weakRuns(q, (double)fine.segs, used, lin(strongDb / 4))) piece(r.lo, r.hi, false, -1);
    if (pieces.size() > 1) for (Piece& p : pieces) {                                       // when is it on? Nothing to tell from one that always is
        if (p.time >= 0) { Burst& b = bs[(size_t)p.time]; b.a = profile(grid, lin(fl.at((double)p.lo / R)) * toFine, b.f); continue; }
        Burst b;
        b.f = {std::clamp((p.lo + (long)Q / 2) / (long)Q, 0l, (long)Ng - 1), std::clamp((p.hi + (long)Q / 2) / (long)Q, 0l, (long)Ng - 1)};
        b.a = profile(grid, lin(fl.at((double)p.lo / R)) * toFine, b.f);
        b.timed = timing(b);
        p.time = (int)bs.size(); bs.push_back(std::move(b));
    }
    joinPieces(pieces, q, (double)fine.segs, bs, cuts);
    evidenceJoin(pieces, bs, (double)Q, cuts);
    std::vector<float> dbg(Ng);
    for (const Piece& p : pieces) {
        const double lo = vf.freq((double)p.lo), hi = vf.freq((double)p.hi);
        if (p.strong) { add(v, lo, hi, 1, nullptr); continue; }
        if (p.burst < 0) { for (long i = std::max(0l, p.lo - 4); i <= std::min((long)Nf - 1, p.hi + 4); i++) dbf[(size_t)i] = (float)dB(q[(size_t)i] * enbw / Nf); add(vf, lo - vf.binHz, hi + vf.binHz, 1, &flat); continue; }
        const Burst& b = bs[(size_t)p.burst];                     // measured while it is on
        for (size_t i = 0; i < Ng; i++) dbg[i] = (float)dB(b.q[i] * enbw / Ng);
        specx::SpecView vg;
        vg.db = dbg.data(); vg.n = (int)Ng; vg.binHz = fs / Ng; vg.f0Hz = -fs / 2; vg.enbw = enbw;
        specx::Floor fg; fg.a = dB(enbw / Ng); fg.b = 0;
        add(vg, lo, hi, (double)b.nOn / grid.T, &fg);
    }
    return out;
}

} // namespace sigid
} // namespace dect2
