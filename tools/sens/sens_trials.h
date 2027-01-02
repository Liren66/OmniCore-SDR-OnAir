// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The trials of the sensitivity tests: one clean signal per mode (Prep), a slice of it per trial with a carrier phase, offset, clock error
// and fresh noise, into a fresh receiver. Most of a sweep's time was making the signal of each trial, so:
//  - noise from a table of Gaussian quantiles read at independent random places (about ten times cheaper than PortableNormal, nothing repeats);
//  - a trial is made chunk by chunk in one pass, and only as far as the receiver is fed;
//  - a clock error resamples the mode's signal once, not once a trial;
//  - a trial already run (same seed, SNR, offset, clock) gives its stored result: the search asks for some points twice.
#pragma once
#include "sens_modes.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <random>
#include <thread>

namespace sens {

// the value below which a unit Gaussian falls with probability (i + 0.5) / 65536, for every i
inline const float* normalQuantiles() {
    static const std::vector<float> t = [] {
        std::vector<float> v(65536);
        double lo = 0;
        for (int i = 32768; i < 65536; i++) {
            const double want = 2 * (i + 0.5) / 65536 - 1;   // erf(x / sqrt 2)
            double a = lo, b = 6;
            for (int k = 0; k < 50; k++) { const double c = 0.5 * (a + b); (std::erf(c * M_SQRT1_2) < want ? a : b) = c; }
            lo = a;
            v[(size_t)i] = (float)a;
            v[(size_t)(65535 - i)] = (float)-a;
        }
        return v;
    }();
    return t.data();
}

// y[i] = src[i] * turn + noise of power sigma2 (src null: noise alone). The noise depends on (key, at + i) only; at is even. y may be src.
inline void turnAddNoise(cf32* y, const cf32* src, size_t n, size_t at, std::complex<float> turn, double sigma2, uint64_t key) {
    const float* q = normalQuantiles();
    const float a = (float)std::sqrt(sigma2 / 2), c = turn.real(), s = turn.imag();
    for (size_t i = 0; i < n; i += 2) {
        const uint64_t z = mix64(key + (uint64_t)((at + i) / 2) * 0x9e3779b97f4a7c15ull);   // 4 x 16 bits: two complex samples
        for (size_t k = 0; k < 2 && i + k < n; k++) {
            const float re = src ? src[i + k].real() : 0.f, im = src ? src[i + k].imag() : 0.f;
            y[i + k] = cf32(re * c - im * s + a * q[(z >> (32 * k)) & 0xffff], re * s + im * c + a * q[(z >> (32 * k + 16)) & 0xffff]);
        }
    }
}

struct Res { bool ok = false; double lockS = -1, good = 0; };

struct Prep {
    Sig base;
    double power = 0, need = 1;
    size_t trialN = 0, maxOff = 0;
    std::atomic<int> used{0};   // trial results used, for the test's own report
    std::mutex mu;
    std::map<std::array<double, 5>, Res> done;
    double ppm = 0;             // the clock error `resampled` is for
    Sig resampled;
    // every trial that runs at the same time asks for the same ppm
    const Sig& atClock(double want) {
        if (want == 0) return base;
        std::lock_guard<std::mutex> lk(mu);
        if (ppm != want) { resampled = Sig(); resampled = clockError(base, want); ppm = want; }
        return resampled;
    }
};

// The samples of one trial, made chunk by chunk and handed to take(x, n, end) until it returns false (end: samples made so far). Returns the
// length of the whole trial.
template <class Take>
inline size_t trialChunks(const Mode& m, Prep& P, double snrDb, double cfoHz, double sroPpm, bool noiseOnly, uint64_t seed, Take&& take) {
    std::mt19937 rng((uint32_t)(seed ^ (seed >> 32)));
    const size_t off = P.maxOff ? (size_t)(mix64(seed ^ 0x51ed) % P.maxOff) : 0;
    const Sig& src = P.atClock(sroPpm);
    const size_t from = std::min(src.size(), (size_t)std::llround((double)off * (1 + sroPpm * 1e-6)));
    const size_t len = std::min(P.trialN, src.size() - from);
    std::uniform_real_distribution<double> U(0, 2 * M_PI);
    const double phase0 = U(rng), sigma2 = P.power * (m.rate / m.bwHz) / std::pow(10.0, snrDb / 10);
    const std::complex<float> turn((float)std::cos(phase0), (float)std::sin(phase0));
    const uint64_t key = mix64(seed ^ 0x6e6f697365ull);
    const size_t chunk = 65536;   // a multiple of shiftAt's 4096
    Sig x(std::min(chunk, len));
    for (size_t o = 0; o < len; o += chunk) {
        const size_t k = std::min(chunk, len - o);
        if (noiseOnly) turnAddNoise(x.data(), nullptr, k, o, 1.f, sigma2, key);
        else if (cfoHz == 0) turnAddNoise(x.data(), src.data() + from + o, k, o, turn, sigma2, key);
        else {
            std::memcpy(static_cast<void*>(x.data()), src.data() + from + o, k * sizeof(cf32));
            shiftAt(x.data(), k, o, cfoHz, m.rate, phase0);
            turnAddNoise(x.data(), x.data(), k, o, 1.f, sigma2, key);
        }
        if (!take(static_cast<const cf32*>(x.data()), k, o + k)) break;
    }
    return len;
}

// early: the caller reads only ok and lockS, so a session whose good count only grows stops once it has both
inline Res trial(const Mode& m, Prep& P, double snrDb, double cfoHz, double sroPpm, bool noiseOnly, uint64_t seed, bool early = false) {
    auto s = m.make(m.rate);
    early = early && s->goodOnlyGrows();
    Res r;
    const size_t len = trialChunks(m, P, snrDb, cfoHz, sroPpm, noiseOnly, seed, [&](const cf32* x, size_t k, size_t end) {
        s->feed(x, k);
        if (r.lockS < 0) { s->settle(); if (s->poll().good >= 1) r.lockS = (double)end / m.rate; }
        return !(early && r.lockS >= 0 && s->poll().good >= P.need);
    });
    s->finish();
    r.good = s->poll().good;
    if (r.lockS < 0 && r.good >= 1) r.lockS = (double)len / m.rate;
    r.ok = r.good >= P.need;
    return r;
}

// one trial fed to several receivers, the same samples made once: the good count of each. The modes differ in the receiver only (the first
// one's rate and bandwidth make the signal). The receivers are not polled while they are fed.
inline std::vector<double> trialGoods(const std::vector<const Mode*>& modes, Prep& P, double snrDb, double cfoHz, double sroPpm, bool noiseOnly, uint64_t seed) {
    std::vector<std::unique_ptr<Session>> s;
    for (const Mode* m : modes) s.push_back(m->make(m->rate));
    trialChunks(*modes[0], P, snrDb, cfoHz, sroPpm, noiseOnly, seed, [&](const cf32* x, size_t k, size_t) {
        for (auto& r : s) r->feed(x, k);
        return true;
    });
    std::vector<double> good;
    for (auto& r : s) { r->finish(); good.push_back(r->poll().good); }
    return good;
}

// fraction of n trials that passed (threads in parallel), median lock time of those that did.
// stopAt >= 0: the caller only compares the result with stopAt. No trial starts once that comparison is settled (enough passes, or too many
// misses for it to come out true); each trial's seed depends on its index only, so the comparison is the one all n trials give: the passes so far
// over n when it holds, the most the point could still reach over n when it does not.
// A mode named x-off is the 3.9 path of mode x and gets the same trials.
inline double rate(const Mode& m, Prep& P, double snr, double cfo, double sro, int n, int threads, double* lock = nullptr, uint64_t salt = 0, double stopAt = -1) {
    std::vector<Res> res((size_t)n);
    std::vector<char> ran((size_t)n, 0);
    int minOk = 0;
    while (stopAt >= 0 && minOk < n && (double)minOk / n < stopAt) minOk++;
    std::atomic<int> next{0}, oks{0}, misses{0};
    auto settled = [&] { return stopAt >= 0 && (oks.load() >= minOk || misses.load() > n - minOk); };
    const bool off = m.id.size() > 4 && m.id.compare(m.id.size() - 4, 4, "-off") == 0;
    const uint64_t modeKey = hashStr(off ? m.id.substr(0, m.id.size() - 4) : m.id);
    auto one = [&](int i) {
        const uint64_t seed = mix64(modeKey ^ salt ^ (uint64_t)(snr * 16 + 4096) * 131 ^ (uint64_t)i);
        const std::array<double, 5> k{snr, cfo, sro, (double)(seed >> 32), (double)(seed & 0xffffffffu)};
        {
            std::lock_guard<std::mutex> lk(P.mu);
            const auto it = P.done.find(k);
            if (it != P.done.end()) return it->second;
        }
        const Res r = trial(m, P, snr, cfo, sro, false, seed, true);
        std::lock_guard<std::mutex> lk(P.mu);
        P.done[k] = r;
        return r;
    };
    auto work = [&] { for (;;) { if (settled()) return; const int i = next++; if (i >= n) return; res[(size_t)i] = one(i); ran[(size_t)i] = 1; P.used++; (res[(size_t)i].ok ? oks : misses)++; } };
    std::vector<std::thread> th;
    for (int k = 0; k < std::max(1, std::min(threads, n)); k++) th.emplace_back(work);
    for (auto& t : th) t.join();
    int ok = 0, miss = 0; std::vector<double> l;
    for (size_t i = 0; i < res.size(); i++) if (ran[i]) { if (res[i].ok) { ok++; l.push_back(res[i].lockS); } else miss++; }
    if (lock) { std::sort(l.begin(), l.end()); *lock = l.empty() ? -1 : l[l.size() / 2]; }
    if (stopAt >= 0 && ok < minOk) return (double)(n - miss) / n;   // stopped on misses: the best the point could still have reached
    return (double)ok / n;
}

// makes the clean signal and counts what a clean run gives; false: nothing
inline bool prepare(const Mode& m, Prep& P) {
    P.trialN = (size_t)(m.secs * m.rate);
    P.maxOff = (size_t)(0.5 * m.secs * m.rate);
    P.base = m.gen(P.trialN + P.maxOff + 64);
    scaleTo(P.base, 0.2);
    P.power = activePower(P.base);
    double g = 0;
    for (int i = 0; i < 2; i++) g += trial(m, P, 60, 0, 0, false, 77 + i).good;
    P.used += 2;
    g /= 2;
    P.need = std::max(1.0, std::floor(0.5 * g));
    return g >= 1;
}

} // namespace sens
