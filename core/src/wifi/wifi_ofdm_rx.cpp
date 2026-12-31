// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi OFDM receiver for non-HT 6 Mbit/s frames at 20 Msps (see wifi_ofdm.h; IEEE 802.11-2020 clause 17).
//
// Stage 1: lag-16 autocorrelation of the short training; a plateau of |C|^2 / P^2 above 0.5 for 24 samples triggers. The metric is worked out in blocks
//   at every 8th sample only (gridBlock); 24 samples in a row above the threshold hold three of those, so only where three in a row are above it
//   is it followed sample by sample (follow). Nothing runs on from block to block, so a broken sample is forgotten after its window.
//   With an input filter (setInputFilter: 802.11p) a cheap look over the unfiltered samples comes first (lookBlock) and the filter runs only where
//   the look, the search or a frame needs its output.
// Stage 2 (a few hundred samples later): coarse carrier offset from the plateau, cross-correlation with the long training symbol to find its
//   start, fine offset from the two long symbols (64 apart), channel estimate, SIGNAL decode.
// Stage 3 (when the whole frame is in the buffer): DATA symbols, soft Viterbi, descramble, FCS.
#include "dect2/wifi/wifi_ofdm.h"
#include "wifi_simd.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/wifi/wifi_proto.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::wifi::ofdm {

namespace {
using dect2::math::kPi;
constexpr int kW = 80;                  // autocorrelation window, samples
constexpr int kLag = 16;
constexpr float kThresh = 0.5f;
constexpr int kMinRun = 24;             // samples the metric must stay above the threshold
constexpr int kSyncWait = 400;          // samples after the trigger before the long training is searched
constexpr int kSearch = 560;            // samples searched for the long training
constexpr int kGrid = 8;                // samples between two values of the block search
constexpr int kWinB = kW / kGrid;
constexpr int kSpan = 512;              // samples searched in one go
constexpr float kGridThresh = 0.49f;    // a little below kThresh: float sums here, double there
constexpr int kLook = 16;               // samples between two values of the look; it uses the first 8 of every 16
constexpr int kLookB = kW / kLook;
constexpr float kLookThresh = 0.2f;     // half as many samples as the search and no filter: far below kThresh. Noise reaches it once in some 3000 values
constexpr int kKeep = 1200;             // history kept behind the newest sample
const int kPilotK[4] = {-21, -7, 7, 21};
const int kPilotBase[4] = {1, 1, 1, -1};
inline int bin(int k) { return (k + kFft) % kFft; }
inline bool isPilot(int k) { return k == -21 || k == -7 || k == 7 || k == 21; }

const std::vector<int>& dataK() {
    static const std::vector<int> v = [] { std::vector<int> r; for (int k = -26; k <= 26; k++) if (k && !isPilot(k)) r.push_back(k); return r; }();
    return v;
}

// Which of the grid points of nb blocks of 8 samples have the metric above the threshold: point i is the window of kW samples that ends with sample
// 8 i + 7 of x. x has kW - 8 + kLag samples before it. Returns whether three in a row are; f[-2], f[-1] are read.
DECT2_SIMD_BODY bool gridBlockBody(const cf32* x, int nb, uint8_t* f) {
    constexpr int kE = kWinB - 1, kB = kSpan / kGrid + kE + 1;
    const float* xs = reinterpret_cast<const float*>(x - kE * kGrid);
    const float* as = xs - 2 * kLag;
    float s[3][kB * kGrid];
    const int n = (nb + kE) * kGrid;
    for (int j = 0; j < n; j++) {
        const float xr = xs[2 * j], xi = xs[2 * j + 1], ar = as[2 * j], ai = as[2 * j + 1];
        s[0][j] = ar * xr + ai * xi;          // a conj(x)
        s[1][j] = ai * xr - ar * xi;
        s[2][j] = xr * xr + xi * xi;
    }
    for (auto& v : s) {
        float t[kB * kGrid / 2], u[kB * kGrid / 4], w[kB], p[kB];
        for (int j = 0; j < n / 2; j++) t[j] = v[2 * j] + v[2 * j + 1];
        for (int j = 0; j < n / 4; j++) u[j] = t[2 * j] + t[2 * j + 1];
        for (int j = 0; j < n / 8; j++) w[j] = u[2 * j] + u[2 * j + 1];
        for (int j = 0; j < nb + 8; j++) p[j] = w[j] + w[j + 1];                       // pairs
        for (int j = 0; j < nb; j++) v[j] = (p[j] + p[j + 2]) + (p[j + 4] + p[j + 6]) + p[j + 8];   // the window's ten blocks
    }
    for (int i = 0; i < nb; i++) f[i] = (uint8_t)((s[0][i] * s[0][i] + s[1][i] * s[1][i] > kGridThresh * s[2][i] * s[2][i]) & (s[2][i] > 0.9e-12f));
    uint8_t any = 0;
    for (int i = 0; i < nb; i++) any |= (uint8_t)(f[i] & f[i - 1] & f[i - 2]);
    return any != 0;
}
DECT2_AVX2_DISPATCH(bool, gridBlock, (const cf32* x, int nb, uint8_t* f), (x, nb, f))

typedef float Vec4f __attribute__((vector_size(16)));

// The look: whether any of nb windows of 80 samples (window i ends with block i of 16 samples from x on) repeats after 16 samples. Of every block
// only the first 8 samples count: what is 16 samples back is then the block before, and any part of the short training repeats as well as the whole.
// x has 80 samples before it.
DECT2_SIMD_BODY bool lookBlockBody(const cf32* x, int nb) {
    constexpr int kE = kLookB - 1;
    float c[3][kSpan / kLook + kE];
    const float* p = reinterpret_cast<const float*>(x - kE * kLook);
    for (int j = 0; j < nb + kE; j++, p += 2 * kLook) {
        Vec4f re = {}, im = {}, pw = {};
        for (int k = 0; k < kLook; k += 4) {
            Vec4f v, a;
            std::memcpy(&v, p + k, sizeof v); std::memcpy(&a, p + k - 2 * kLag, sizeof a);
            re += a * v;                                                 // a conj(x)
            im += a * __builtin_shufflevector(v, v, 1, 0, 3, 2);         // its imaginary part: the odd values less the even ones
            pw += v * v;
        }
        c[0][j] = (re[0] + re[1]) + (re[2] + re[3]);
        c[1][j] = (im[1] - im[0]) + (im[3] - im[2]);
        c[2][j] = (pw[0] + pw[1]) + (pw[2] + pw[3]);
    }
    int any = 0;
    for (int i = 0; i < nb; i++) {
        float w[3];
        for (int q = 0; q < 3; q++) w[q] = (c[q][i] + c[q][i + 1]) + (c[q][i + 2] + c[q][i + 3]) + c[q][i + 4];
        any |= (int)(w[0] * w[0] + w[1] * w[1] > kLookThresh * w[2] * w[2]);
    }
    return any != 0;
}
DECT2_AVX2_DISPATCH(bool, lookBlock, (const cf32* x, int nb), (x, nb))

// 16 outputs of a symmetrical filter of 2 m + 1 taps, h[0] the outermost and h[m] the middle one: output i is the filter over x[i] ... x[i + 2 m]
constexpr int kFirOut = 16;
template <class V> DECT2_SIMD_BODY void firBody(const cf32* x, const float* h, int m, float* out) {
    constexpr int kL = (int)(sizeof(V) / sizeof(float)), kN = 2 * kFirOut / kL;
    const float* a = reinterpret_cast<const float*>(x);
    const float* z = a + 4 * m;
    V s[kN];
    for (int q = 0; q < kN; q++) { std::memcpy(&s[q], a + 2 * m + q * kL, sizeof(V)); s[q] = s[q] * h[m]; }
    for (int k = 0; k < m; k++)
        for (int q = 0; q < kN; q++) {
            V u, v;
            std::memcpy(&u, a + 2 * k + q * kL, sizeof u); std::memcpy(&v, z - 2 * k + q * kL, sizeof v);
            s[q] += (u + v) * h[k];
        }
    std::memcpy(out, s, sizeof s);
}
#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET void firAvx2(const cf32* x, const float* h, int m, float* out) { firBody<Vec8f>(x, h, m, out); }
void fir16(const cf32* x, const float* h, int m, float* out) { if (cpuHasAvx2()) firAvx2(x, h, m, out); else firBody<Vec4f>(x, h, m, out); }
#else
void fir16(const cf32* x, const float* h, int m, float* out) { firBody<Vec4f>(x, h, m, out); }
#endif

// |sum over i of y[d + i] conj(L[i])| for d < n (n rounded up to 8 values written)
DECT2_SIMD_BODY void ltfCorrBody(const float* yr, const float* yi, const float* lr, const float* li, int n, float* mm) {
    for (int d = 0; d < n; d += 8) {
        Vec8f r = {}, q = {};
        for (int i = 0; i < kFft; i++) {
            Vec8f a, b;
            DECT2_VEC_LOAD(a, yr + d + i); DECT2_VEC_LOAD(b, yi + d + i);
            r += a * lr[i] + b * li[i];
            q += b * lr[i] - a * li[i];
        }
        const Vec8f e = r * r + q * q;
        DECT2_VEC_STORE(mm + d, e);
        for (int k = 0; k < 8; k++) mm[d + k] = std::sqrt(mm[d + k]);
    }
}
DECT2_AVX2_DISPATCH(void, ltfCorr, (const float* yr, const float* yi, const float* lr, const float* li, int n, float* mm), (yr, yi, lr, li, n, mm))
} // namespace

struct OfdmRx::Impl {
    FrameCb cb;
    Stats st;
    std::vector<cf32> b;                // samples base ... base + b.size() - 1
    int64_t base = 0, n = 0;            // n: samples received in all

    // With an input filter: the received samples are in `raw`, sample i (which is then the filter's output, half its length late) being the filter over
    // raw[i - base] ... raw[i - base + 2 m], and b holds only the outputs f0 ... f1 - 1
    std::vector<float> taps;            // the outermost to the middle one; empty: no filter
    int m = 0;
    std::vector<cf32> raw;
    int64_t f0 = 0, f1 = 0;
    int64_t searched = kFirst;          // the search does not go back before this
    int64_t lookTo = 0;                 // up to here the look has said yes
    static constexpr int64_t kFirst = kW + kLag + 2;
    int64_t pos = kFirst;               // the next sample the search looks at
    int64_t trig = -1;                  // index where the plateau was recognised
    double cfoCoarse = 0;
    Fft fft{kFft};

    // a decoded packet waiting for its last sample
    bool pending = false;
    int64_t pd = 0, pend = 0;
    int64_t lastEnd = 0;                // where the last decoded packet ended
    double pcfo = 0;
    int plen = 0, pnsym = 0;
    std::vector<cf32> H;                // channel estimate per carrier index k + 26 (0 for DC)
    float havg = 1;
    cf32 G[53];                         // 1 / H
    float W[53] = {};

    const cf32& at(int64_t i) const { return b[(size_t)(i - base)]; }

    void reset() {
        b.clear(); base = n = 0; pos = kFirst; trig = -1; pending = false; lastEnd = 0;
        raw.assign((size_t)(2 * m), cf32(0, 0)); f0 = f1 = 0; searched = kFirst; lookTo = 0;
    }

    // Makes the filter's outputs from .. to - 1 (as far as they are received) be in b
    void need(int64_t from, int64_t to) {
        if (taps.empty()) return;
        from = std::max(from, base); to = std::min(to, n);
        if (from >= to) return;
        if ((int64_t)b.size() < to - base) b.resize((size_t)(n - base));
        if (f0 >= f1 || from > f1 || to < f0) f0 = f1 = from;
        if (from < f0) { filter(from, f0); f0 = from; }
        if (to > f1) { filter(f1, to); f1 = to; }
    }
    void filter(int64_t from, int64_t to) {
        const size_t e = (size_t)(to - base);
        size_t i = (size_t)(from - base);
        for (; i + kFirOut <= e; i += kFirOut) fir16(raw.data() + i, taps.data(), m, reinterpret_cast<float*>(b.data() + i));
        if (i == e) return;
        cf32 t[kFirOut];                                             // the last ones: 16 that end with the last
        const size_t s = e >= kFirOut ? e - kFirOut : 0;             // (the first 16 are received before anything is asked for)
        fir16(raw.data() + s, taps.data(), m, reinterpret_cast<float*>(t));
        std::copy(t + (i - s), t + (e - s), b.begin() + (ptrdiff_t)i);
    }

    // The look at the samples from pos on. False: nothing there, pos is after them (or, with too few of them, where it was: stuck)
    bool look(int64_t end, bool& stuck) {
        stuck = false;
        if (pos < lookTo) return true;
        const int64_t s = pos & ~(int64_t)(kLook - 1);
        const int nb = (int)std::min<int64_t>((end - s) / kLook, kSpan / kLook);
        if (nb < 1) { stuck = true; return false; }
        if (!lookBlock(raw.data() + (s - base + m), nb)) { pos = s + nb * kLook; return false; }
        lookTo = s + nb * kLook;
        pos = std::max(searched, pos - 2 * kLook);                  // a run may have started before
        return true;
    }

    // Samples s .. s + cnt - 1 turned by -f (phase 0 at sample ref), into the real and imaginary rows: a table of 64 steps times the phase at the
    // start of every 64
    double tabF = 1e300;
    float tabR[kFft], tabI[kFft];
    void derotate(int64_t s, int cnt, double f, int64_t ref, float* outR, float* outI) {
        const double w = -2 * kPi * f / kRate;
        if (f != tabF) { tabF = f; for (int i = 0; i < kFft; i++) { tabR[i] = (float)std::cos(w * i); tabI[i] = (float)std::sin(w * i); } }
        for (int o = 0; o < cnt; o += kFft) {
            const double ph = w * (double)(s + o - ref);
            const float pr = (float)std::cos(ph), pi = (float)std::sin(ph);
            const float* x = reinterpret_cast<const float*>(b.data() + (s + o - base));
            const int k = std::min(kFft, cnt - o);
            for (int i = 0; i < k; i++) {
                const float cr = pr * tabR[i] - pi * tabI[i], ci = pr * tabI[i] + pi * tabR[i];
                outR[o + i] = x[2 * i] * cr - x[2 * i + 1] * ci;
                outI[o + i] = x[2 * i] * ci + x[2 * i + 1] * cr;
            }
        }
    }

    // FFT of 64 derotated samples starting at s: carriers k = -26 .. 26 into out[k + 26]
    void carriers(int64_t s, double f, int64_t ref, cf32* out) {
        float r[kFft], q[kFft];
        derotate(s, kFft, f, ref, r, q);
        cf32 t[kFft];
        for (int i = 0; i < kFft; i++) t[i] = cf32(r[i], q[i]);
        fft.forward(t);
        for (int k = -26; k <= 26; k++) out[k + 26] = t[bin(k)];
    }

    // The metric sample by sample over from .. to; true: a trigger (trig, cfoCoarse). Otherwise pos is where the search goes on: after `to`, or at the
    // start of a run that is not finished there.
    bool follow(int64_t from, int64_t to) {
        const cf32* bp = b.data() - base;
        auto lagC = [&](int64_t i, int lag) { return std::complex<double>(at(i - lag)) * std::conj(std::complex<double>(at(i))); };
        std::complex<double> C(0, 0), bestC(0, 0);
        double P = 0, bestM = 0;
        int run = 0;
        for (int64_t i = from - kW; i < from; i++) { C += lagC(i, kLag); P += (double)std::norm(bp[i]); }
        for (int64_t m = from; m <= to; m++) {
            C += lagC(m, kLag) - lagC(m - kW, kLag);
            P += (double)std::norm(bp[m]) - (double)std::norm(bp[m - kW]);
            const double nc = std::norm(C);
            if (!(P > 1e-12 && nc > kThresh * P * P)) { run = 0; bestM = 0; continue; }
            const double met = nc / (P * P);
            if (met > bestM) { bestM = met; bestC = C; }
            if (++run < kMinRun) continue;
            // A narrowband signal (a Bluetooth packet, a carrier) repeats after 16 samples as well, but it also does after 8: the short
            // training does not (its tones lie 1.25 MHz apart, so half of them turn by half a cycle in 8 samples and the sum cancels). Such a
            // trigger would only cost a long-training search that fails.
            std::complex<double> c8(0, 0);
            for (int64_t i = m - kW + 9; i <= m; i++) c8 += lagC(i, 8);
            if (std::abs(c8) > 0.5 * std::sqrt(nc)) { run = 0; bestM = 0; st.narrow++; continue; }
            trig = m; st.triggers++; cfoCoarse = -std::arg(bestC) * kRate / (2 * kPi * kLag);
            return true;
        }
        pos = to + 1 - run;
        return false;
    }

    // The search from pos to sample `end` (not included; a multiple of 8). True: a trigger.
    bool search(int64_t end) {
        while (pos < end) {
            if (!taps.empty()) {
                bool stuck;
                if (!look(end, stuck)) { if (stuck) return false; continue; }
            }
            const int64_t start = pos, g0 = pos / kGrid;         // the first grid point at or after pos: sample 8 g0 + 7
            const int nb = (int)std::min<int64_t>(end / kGrid - g0, kSpan / kGrid);
            uint8_t fl[kSpan / kGrid + 3] = {};
            uint8_t* f = fl + 2;                                 // two points before the first, not above; one after the last
            need(g0 * kGrid - kW - kLag, (g0 + nb) * kGrid);
            const bool any = gridBlock(b.data() + (g0 * kGrid - base), nb, f);
            const int64_t last = (g0 + nb) * kGrid - 1;
            if (any) {
                for (int i = 0; i < nb;) {
                    if (!f[i]) { i++; continue; }
                    int e = i;
                    while (e < nb && f[e]) e++;
                    if (e - i >= 3 && follow(std::max(pos, (g0 + i) * kGrid), std::min(last, (g0 + e) * kGrid + kGrid - 1))) return true;
                    i = e;
                }
            }
            // a run may be starting at the last points: go on from before them (never back to where this round began)
            int t = nb;
            while (t > 0 && nb - t < 3 && f[t - 1]) t--;
            const int64_t next = nb - t < 3 ? (g0 + t) * kGrid : last - kMinRun;
            if (t == nb) pos = last + 1;
            else if (next > pos) pos = next;
            else if (pos <= start) return false;                 // too little to decide: wait for more samples (follow() may have moved pos past `next`: a steady carrier)
            searched = pos;
        }
        return false;
    }

    // long-training search and SIGNAL decode; true: a frame is pending
    bool sync() {
        const int64_t n = trig + kSyncWait;   // what is looked at does not depend on how much more is in the buffer
        const std::vector<cf32>& L = ltfSymbol();
        const int64_t r0 = std::max({base, trig - 260, lastEnd});   // not back into the packet before: a stronger one would hide this one
        const int64_t rEnd = std::min(n - (kFft * 2 + 4), r0 + kSearch);
        if (rEnd <= r0) { st.noSync++; return false; }
        need(r0, n);
        // derotate the search region once
        const size_t cnt = (size_t)(rEnd - r0) + 2 * kFft + 4;
        std::vector<float> yr(cnt + 8, 0.f), yi(cnt + 8, 0.f);
        derotate(r0, (int)std::min<int64_t>((int64_t)cnt, n - r0), cfoCoarse, r0, yr.data(), yi.data());
        float lr[kFft], li[kFft];
        for (int i = 0; i < kFft; i++) { lr[i] = L[(size_t)i].real(); li[i] = L[(size_t)i].imag(); }
        std::vector<float> mm((size_t)(rEnd - r0) + 8);
        ltfCorr(yr.data(), yi.data(), lr, li, (int)(rEnd - r0), mm.data());
        mm.resize((size_t)(rEnd - r0));
        double mean = 0;
        for (float v : mm) mean += v;
        mean /= (double)mm.size();
        size_t bd = 0; float bv = 0;
        for (size_t d = 0; d + kFft < mm.size(); d++) { const float v = mm[d] + mm[d + kFft]; if (v > bv) { bv = v; bd = d; } }
        if (bv < 6 * mean) { st.noSync++; return false; }   // no sharp long-training pair
        // fine offset from the two long symbols
        std::complex<double> cc(0, 0);
        for (int i = 0; i < kFft; i++) {
            const size_t p = bd + (size_t)i, q = p + kFft;
            cc += std::complex<double>((double)yr[p] * yr[q] + (double)yi[p] * yi[q], (double)yi[p] * yr[q] - (double)yr[p] * yi[q]);
        }
        const double f = cfoCoarse - std::arg(cc) * kRate / (2 * kPi * kFft);
        const int64_t d0 = r0 + (int64_t)bd;
        if (d0 < base || d0 + 128 + kSym + 4 > n) { st.noSync++; return false; }
        pcfo = f; pd = d0;
        // channel estimate from the two long symbols
        cf32 A[53], B[53];
        carriers(d0, f, d0, A);
        carriers(d0 + kFft, f, d0, B);
        H.assign(53, cf32(0, 0));
        double hp = 0;
        for (int k = -26; k <= 26; k++) {
            if (!k) continue;
            const float l = (float)ltfSign(k);
            H[(size_t)(k + 26)] = (A[k + 26] + B[k + 26]) * 0.5f * l;   // L is +-1: dividing by it is multiplying
            hp += std::norm(H[(size_t)(k + 26)]);
        }
        havg = (float)(hp / 52);
        if (havg < 1e-12f) { st.noSync++; return false; }
        // its inverse, and how much a carrier's soft values count
        for (int k = 0; k < 53; k++) {
            const float p = std::norm(H[(size_t)k]);
            G[k] = p > 1e-30f ? std::conj(H[(size_t)k]) / p : cf32(0, 0);   // no channel: an erasure
            W[k] = p / havg;
        }
        // SIGNAL
        std::vector<float> soft(48);
        float sigErr = 0;
        symbol(d0 + 128, 0, soft.data(), sigErr, nullptr);
        std::vector<float> de(48);
        for (int k = 0; k < 48; k++) de[(size_t)k] = soft[(size_t)(3 * (k % 16) + k / 16)];
        uint8_t bits[24];
        std::vector<float> s2(48);
        for (int i = 0; i < 24; i++) { s2[(size_t)(2 * i)] = de[(size_t)(2 * i)]; s2[(size_t)(2 * i + 1)] = de[(size_t)(2 * i + 1)]; }
        viterbiDecode(s2.data(), 24, bits);
        uint8_t par = 0;
        for (int i = 0; i < 18; i++) par ^= bits[i];
        int len = 0;
        for (int i = 0; i < 12; i++) len |= bits[5 + i] << i;
        int tail = 0;
        for (int i = 18; i < 24; i++) tail |= bits[i];
        if (par || bits[4] || tail) { st.signalBad++; return false; }
        const int rate = bits[0] | bits[1] << 1 | bits[2] << 2 | bits[3] << 3;
        pqpsk = allowQpsk && rate == kRate12;
        if (rate != kRate6 && !pqpsk) { st.otherRate++; st.signalOk++; pos = std::max(pos, d0 + 208 + 80); return false; }
        if (len < 14 || len > 4095) { st.signalBad++; return false; }
        st.signalOk++;
        plen = len;
        const int dbps = pqpsk ? 48 : 24;       // data bits per symbol; the receiver only reads the two lowest rates
        pnsym = (16 + 8 * len + 6 + dbps - 1) / dbps;
        pend = d0 + 208 + (int64_t)kSym * pnsym;
        return true;
    }

    static int ltfSign(int k) {
        static const int8_t L[53] = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
                                     1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1};
        return L[k + 26];
    }

    // One symbol at start s (the start of its 80 samples): equalise, track the pilots, 48 soft values (a one positive). err accumulates the
    // squared distance of the decided points, nErr counts them
    int nErr = 0;
    bool allowQpsk = false, pqpsk = false;
    void symbol(int64_t s, int index, float* soft, float& err, double* /*unused*/) {
        cf32 Y[53];
        carriers(s + kCp, pcfo, pd, Y);
        const int pol = pilotPolarity(index);
        std::complex<double> acc(0, 0);
        cf32 E[53];
        for (int k = 0; k < 53; k++) E[k] = cf32(Y[k].real() * G[k].real() - Y[k].imag() * G[k].imag(), Y[k].real() * G[k].imag() + Y[k].imag() * G[k].real());
        for (int i = 0; i < 4; i++) acc += std::complex<double>(E[kPilotK[i] + 26]) * (double)(kPilotBase[i] * pol);
        const double a = std::arg(acc);
        double num = 0, den = 0;
        for (int i = 0; i < 4; i++) {
            const std::complex<double> v = std::complex<double>(E[kPilotK[i] + 26]) * (double)(kPilotBase[i] * pol) * std::polar(1.0, -a);
            num += kPilotK[i] * std::arg(v); den += (double)kPilotK[i] * kPilotK[i];
        }
        const double slope = den > 0 ? num / den : 0;
        // e^(-j (a + slope k)) from carrier to carrier
        std::complex<double> tw[53];
        const std::complex<double> tstep = std::polar(1.0, -slope);
        tw[0] = std::polar(1.0, -(a - 26 * slope));
        for (int k = 1; k < 53; k++) tw[k] = {tw[k - 1].real() * tstep.real() - tw[k - 1].imag() * tstep.imag(), tw[k - 1].real() * tstep.imag() + tw[k - 1].imag() * tstep.real()};
        const auto& dk = dataK();
        for (int j = 0; j < 48; j++) {
            const int k = dk[(size_t)j];
            const double er = E[k + 26].real(), ei = E[k + 26].imag();
            const std::complex<double> e(er * tw[k + 26].real() - ei * tw[k + 26].imag(), er * tw[k + 26].imag() + ei * tw[k + 26].real());
            const float w = W[k + 26];
            if (pqpsk && index > 0) {        // SIGNAL is always BPSK
                soft[2 * j] = (float)e.real() * w; soft[2 * j + 1] = (float)e.imag() * w;
                const double dr = std::fabs(e.real()) * std::sqrt(2.0) - 1.0, di = std::fabs(e.imag()) * std::sqrt(2.0) - 1.0;
                err += (float)(dr * dr + di * di);
            } else {
                soft[j] = (float)e.real() * w;
                const double dr = std::fabs(e.real()) - 1.0;
                err += (float)(dr * dr + e.imag() * e.imag());
            }
            nErr++;
        }
    }

    void decodeData() {
        need(pd - 320, pend);
        const int cbps = pqpsk ? 96 : 48;
        std::vector<float> coded((size_t)pnsym * cbps);
        float err = 0;
        nErr = 0;
        for (int s = 0; s < pnsym; s++) {
            float soft[96];
            symbol(pd + 208 + (int64_t)kSym * s, s + 1, soft, err, nullptr);
            for (int k = 0; k < cbps; k++) coded[(size_t)s * cbps + (size_t)k] = soft[cbps / 16 * (k % 16) + k / 16];     // Equation 17-17; the second permutation does nothing below 16-QAM
        }
        const int nb = 16 + 8 * plen + 6;
        std::vector<uint8_t> bits((size_t)nb);
        viterbiDecode(coded.data(), nb, bits.data());
        // the first seven SERVICE bits are zero before scrambling, so the first seven decoded bits are the scrambler's output: its state is those bits
        unsigned stt = 0;
        for (int i = 0; i < 7; i++) stt |= (unsigned)bits[(size_t)i] << (6 - i);
        std::vector<uint8_t> rest(bits.begin() + 7, bits.end());
        scramble(rest, (uint8_t)stt);
        std::vector<uint8_t> f((size_t)plen, 0);
        for (int i = 0; i < plen; i++) for (int k = 0; k < 8; k++) f[(size_t)i] |= (uint8_t)(rest[(size_t)(9 + 8 * i + k)] << k);
        const size_t nn = f.size() - 4;
        const uint32_t got = (uint32_t)f[nn] | (uint32_t)f[nn + 1] << 8 | (uint32_t)f[nn + 2] << 16 | (uint32_t)f[nn + 3] << 24;
        if (crc32(f.data(), nn) != got) { st.framesBad++; return; }
        st.framesOk++;
        Info in;
        in.cfoHz = pcfo; in.at = pd; in.length = plen; in.rateMbps = pqpsk ? 12 : 6;
        in.snrDb = nErr ? (float)(-10 * std::log10(err / (float)nErr + 1e-9)) : 0;
        double pw = 0;
        const int64_t a = std::max(base, pd - 320), z = std::min(n, pend);
        for (int64_t i = a; i < z; i++) pw += std::norm(at(i));
        in.rssiDb = (float)(10 * std::log10(pw / (double)std::max<int64_t>(1, z - a) + 1e-20));
        if (cb) cb(f.data(), nn, in);
    }

    void work() {
        for (;;) {
            if (pending) {
                if (n < pend + 4) return;
                decodeData();
                pending = false; searched = pos = lastEnd = pend;
            } else if (trig >= 0) {
                if (n < trig + kSyncWait) return;
                pos = trig + kSyncWait;
                pending = sync();
                searched = pos;
                trig = -1;
            } else {
                if (n - pos < kSpan || !search(n & ~(int64_t)(kGrid - 1))) return;
            }
        }
    }

    void trim() {
        int64_t keep = std::min(n, pos) - kKeep;
        if (trig >= 0) keep = std::min(keep, trig - 300);
        if (pending) keep = std::min(keep, pd - 400);
        if (keep - base <= (1 << 14)) return;
        const ptrdiff_t drop = (ptrdiff_t)(keep - base);
        base = keep;
        if (taps.empty()) { b.erase(b.begin(), b.begin() + drop); return; }
        raw.erase(raw.begin(), raw.begin() + drop);
        if (f1 <= base) { b.clear(); f0 = f1 = base; }
        else { b.erase(b.begin(), b.begin() + drop); f0 = std::max(f0, base); }
    }
};

OfdmRx::OfdmRx() : p_(std::make_unique<Impl>()) {}
OfdmRx::~OfdmRx() = default;
void OfdmRx::setCallback(FrameCb cb) { p_->cb = std::move(cb); }
void OfdmRx::setAllowQpsk(bool on) { p_->allowQpsk = on; }
void OfdmRx::setInputFilter(const std::vector<float>& taps) {
    p_->m = (int)(taps.size() / 2);
    p_->taps.assign(taps.begin(), taps.begin() + (ptrdiff_t)((taps.size() + 1) / 2));
    p_->reset();
}
void OfdmRx::reset() { p_->reset(); }
const OfdmRx::Stats& OfdmRx::stats() const { return p_->st; }
void OfdmRx::feed(const cf32* x, size_t cnt) {
    Impl& m = *p_;
    for (size_t i = 0; i < cnt;) {
        const size_t k = std::min<size_t>(cnt - i, 4096);
        std::vector<cf32>& in = m.taps.empty() ? m.b : m.raw;
        const size_t o = in.size();
        in.resize(o + k);
        copyClean(x + i, k, in.data() + o);
        m.n += (int64_t)k;
        m.work();
        m.trim();
        i += k;
    }
}

} // namespace dect2::wifi::ofdm
