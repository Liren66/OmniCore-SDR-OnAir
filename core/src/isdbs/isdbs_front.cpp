// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-S receiver front end, see isdbs_front.h.
#include "isdbs_front.h"
#include "../dvbs/dvbs_simd.h"
#include "dect2/dvbs/dvbs_gen.h"     // rrcAt
#include "dect2/common/mathconst.h"
#include "dect2/isdbs/isdbs.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace isdbs {

namespace {
constexpr int kPhases = 256;                 // filter positions per sample
constexpr float kMaxIn = 1e6f;               // a component beyond this (or not a number) is not a signal: the sample counts as zero
constexpr float kMaxOut = 8.f;               // symbols have unit power: nothing real is larger
constexpr double kSpanSyms = 9.5;            // length of the matched filter in symbols
constexpr int kMinFours = 4, kMaxFours = 15; // and in fours of taps: from 39 Msample/s (1.35 samples a symbol) to just under 6 samples a symbol
constexpr int kBlock = 8, kHeld = 4;         // tracking: one correction for kHeld blocks of kBlock symbols
constexpr int kDenseSyms = 2 * kFrameSyms;   // the slow loop starts with the detector on every symbol for this long ...
constexpr int kMiddleSyms = 4 * kFrameSyms;  // ... and narrows once more this long after that
// Loop bandwidths times the symbol period. Searching: at 0.01 the noise near the threshold made the loop slip a symbol in every eighth
// search window (QPSK 1/2 at 3 dB; BPSK at 0.6 dB: three of four), the two headers were no longer one frame apart and the signal was
// missed; at 0.005 none of 300 did, and a clock 1000 ppm off is still followed. Tracking,
// narrowing in steps: what the wider loop left in the integrator must not become a slip.
constexpr double kBnSearch = 0.005, kBnDense = 0.002, kBnMiddle = 0.0006, kBnTrack = 0.0002;

// Four (with AVX2 eight) pairs of floats at x, split into re and im
struct In4 {
    typedef float F __attribute__((vector_size(16)));
    typedef int32_t I __attribute__((vector_size(16)));
    static constexpr int kWide = 4;
};
DECT2_SIMD_BODY void split(const float* x, In4::F& r, In4::F& i) {
    In4::F a, b;
    std::memcpy(&a, x, 16); std::memcpy(&b, x + 4, 16);
    r = __builtin_shufflevector(a, b, 0, 2, 4, 6); i = __builtin_shufflevector(a, b, 1, 3, 5, 7);
}
#if defined(DECT2_X86_DISPATCH)
struct In8 {
    typedef float F __attribute__((vector_size(32)));
    typedef int32_t I __attribute__((vector_size(32)));
    static constexpr int kWide = 8;
};
DECT2_SIMD_BODY void split(const float* x, In8::F& r, In8::F& i) {
    In4::F q[4];
    std::memcpy(q, x, 64);
    const In8::F a = __builtin_shufflevector(q[0], q[2], 0, 1, 2, 3, 4, 5, 6, 7), b = __builtin_shufflevector(q[1], q[3], 0, 1, 2, 3, 4, 5, 6, 7);
    r = __builtin_shufflevector(a, b, 0, 2, 8, 10, 4, 6, 12, 14); i = __builtin_shufflevector(a, b, 1, 3, 9, 11, 5, 7, 13, 15);
}
#endif

// One block of n samples (a multiple of eight): less `dc`, turned by (c, s) times the table, split into re and im; `sum` gets the sum of the
// samples. False when a sample is not usable: then nothing it wrote counts.
struct MixArgs { const float* x; size_t n; float dcRe, dcIm, c, s; const float *tc, *ts; float *re, *im, *sum; bool turn; };
template <class V> DECT2_SIMD_BODY bool mixBody(const MixArgs& g) {
    typedef typename V::F F;
    typedef typename V::I I;
    constexpr int W = V::kWide;
    constexpr size_t kBytes = sizeof(F);
    const F zero = {};
    const F dr = zero + g.dcRe, di = zero + g.dcIm, c = zero + g.c, s = zero + g.s, top = zero + kMaxIn;
    const I mask = I{} + 0x7fffffff;
    F sr = {}, si = {};
    I ok = ~I{};
    for (size_t k = 0; k < g.n; k += W) {
        F r, i;
        split(g.x + 2 * k, r, i);
        ok &= ((F)((I)r & mask) <= top) & ((F)((I)i & mask) <= top);
        sr += r; si += i;
        r -= dr; i -= di;
        if (g.turn) {
            F tc, ts;
            std::memcpy(&tc, g.tc + k, kBytes); std::memcpy(&ts, g.ts + k, kBytes);
            const F a = c * tc - s * ts, b = c * ts + s * tc, t = r * a - i * b;
            i = r * b + i * a;
            r = t;
        }
        std::memcpy(g.re + k, &r, kBytes); std::memcpy(g.im + k, &i, kBytes);
    }
    float u[W], v[W];
    int32_t o[W], all = -1;
    std::memcpy(u, &sr, kBytes); std::memcpy(v, &si, kBytes); std::memcpy(o, &ok, kBytes);
    g.sum[0] = g.sum[1] = 0;
    for (int k = 0; k < W; k++) { g.sum[0] += u[k]; g.sum[1] += v[k]; all &= o[k]; }
    return all != 0;
}
#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET bool mixAvx2(const MixArgs& g) { return mixBody<In8>(g); }
bool mixBlock(const MixArgs& g) { return cpuHasAvx2() ? mixAvx2(g) : mixBody<In4>(g); }
#else
bool mixBlock(const MixArgs& g) { return mixBody<In4>(g); }
#endif

// Eight filter outputs: re[k], im[k] = row (at >> 32) mod kPhases of the bank against xr, xi around the sample at >> kPosBits, at going on by
// `step` each time. NV: the taps in fours, known to the compiler. A row takes `kRow<NV>` floats, zeros at the end where the taps leave some.
constexpr int kPosBits = 40;                 // positions count 2^-40 of a sample
static_assert((1 << (kPosBits - 32)) == kPhases, "the upper byte of a position's fraction is the filter row");
template <int NV> constexpr int kRow = (NV + 1) / 2 * 8;

#if defined(DVBS_NEON) && defined(__aarch64__)
template <int NV> inline void strobes8(const float* bank, const float* xr, const float* xi, int64_t at, int64_t step, float* re, float* im) {
    xr -= 2 * NV - 1; xi -= 2 * NV - 1;
    for (int g = 0; g < 8; g += 4) {
        float32x4_t s[8];
        for (int k = 0; k < 4; k++, at += step) {
            const float* h = bank + ((at >> 32) & (kPhases - 1)) * kRow<NV>;
            const float* r = xr + (at >> kPosBits);
            const float* i = xi + (at >> kPosBits);
            const float32x4_t h0 = vld1q_f32(h);
            float32x4_t a = vmulq_f32(h0, vld1q_f32(r)), b = vmulq_f32(h0, vld1q_f32(i));
            for (int j = 1; j < NV; j++) {
                const float32x4_t hj = vld1q_f32(h + 4 * j);
                a = vfmaq_f32(a, hj, vld1q_f32(r + 4 * j));
                b = vfmaq_f32(b, hj, vld1q_f32(i + 4 * j));
            }
            s[k] = a; s[4 + k] = b;
        }
        vst1q_f32(re + g, vpaddq_f32(vpaddq_f32(s[0], s[1]), vpaddq_f32(s[2], s[3])));
        vst1q_f32(im + g, vpaddq_f32(vpaddq_f32(s[4], s[5]), vpaddq_f32(s[6], s[7])));
    }
}
#else
template <int NV> inline void strobes8Plain(const float* bank, const float* xr, const float* xi, int64_t at, int64_t step, float* re, float* im) {
    typedef float V4f __attribute__((vector_size(16)));
    const auto get = [](const float* f) { V4f r; std::memcpy(&r, f, 16); return r; };
    xr -= 2 * NV - 1; xi -= 2 * NV - 1;
    for (int k = 0; k < 8; k++, at += step) {
        const float* h = bank + ((at >> 32) & (kPhases - 1)) * kRow<NV>;
        const float* r = xr + (at >> kPosBits);
        const float* i = xi + (at >> kPosBits);
        const V4f h0 = get(h);
        V4f a = h0 * get(r), b = h0 * get(i);
        for (int j = 1; j < NV; j++) {
            const V4f hj = get(h + 4 * j);
            a += hj * get(r + 4 * j);
            b += hj * get(i + 4 * j);
        }
        re[k] = (a[0] + a[2]) + (a[1] + a[3]);
        im[k] = (b[0] + b[2]) + (b[1] + b[3]);
    }
}
#if defined(DVBS_AVX2_DOT)
template <int NV> DECT2_AVX2_TARGET void strobes8Avx2(const float* bank, const float* xr, const float* xi, int64_t at, int64_t step, float* re, float* im) {
    xr -= 2 * NV - 1; xi -= 2 * NV - 1;
    for (int g = 0; g < 8; g += 2) {
        __m256 s[4];
        for (int k = 0; k < 2; k++, at += step) {
            const float* h = bank + ((at >> 32) & (kPhases - 1)) * kRow<NV>;
            const float* r = xr + (at >> kPosBits);
            const float* i = xi + (at >> kPosBits);
            const __m256 h0 = _mm256_loadu_ps(h);
            __m256 a = _mm256_mul_ps(h0, _mm256_loadu_ps(r)), b = _mm256_mul_ps(h0, _mm256_loadu_ps(i));
            for (int j = 8; j < kRow<NV>; j += 8) {
                const __m256 hj = _mm256_loadu_ps(h + j);
                a = _mm256_fmadd_ps(hj, _mm256_loadu_ps(r + j), a);
                b = _mm256_fmadd_ps(hj, _mm256_loadu_ps(i + j), b);
            }
            s[2 * k] = a; s[2 * k + 1] = b;
        }
        const __m256 u = _mm256_hadd_ps(_mm256_hadd_ps(s[0], s[2]), _mm256_hadd_ps(s[1], s[3]));   // re0 re1 im0 im1 in each half
        const __m128 v = _mm_add_ps(_mm256_castps256_ps128(u), _mm256_extractf128_ps(u, 1));
        _mm_storel_pi(reinterpret_cast<__m64*>(re + g), v);
        _mm_storeh_pi(reinterpret_cast<__m64*>(im + g), v);
    }
}
#endif
template <int NV> inline void strobes8(const float* bank, const float* xr, const float* xi, int64_t at, int64_t step, float* re, float* im) {
#if defined(DVBS_AVX2_DOT)
    if (cpuHasAvx2()) return strobes8Avx2<NV>(bank, xr, xi, at, step, re, im);
#endif
    strobes8Plain<NV>(bank, xr, xi, at, step, re, im);
}
#endif

inline float bounded(float v) { v = v < kMaxOut ? v : kMaxOut; return v > -kMaxOut ? v : -kMaxOut; }

DECT2_SIMD_BODY void rotateBody(const cf32* in, size_t n, double phase, double step, cf32* out) {
    const float* x = reinterpret_cast<const float*>(in);
    float* y = reinterpret_cast<float*>(out);
    const std::complex<double> s1(std::cos(step), -std::sin(step));
    std::complex<double> s8 = s1 * s1; s8 *= s8; s8 *= s8;
    // eight turning phasors, set afresh every 512 symbols
    for (size_t i0 = 0; i0 < n; i0 += 512) {
        const size_t e = std::min(n, i0 + 512);
        const double a = phase + step * (double)i0;
        std::complex<double> r(std::cos(a), -std::sin(a));
        float c[8], s[8];
        for (int k = 0; k < 8; k++) { c[k] = (float)r.real(); s[k] = (float)r.imag(); r *= s1; }
        Vec8f pr, pi;
        DECT2_VEC_LOAD(pr, c); DECT2_VEC_LOAD(pi, s);
        const float cr = (float)s8.real(), ci = (float)s8.imag();
        size_t i = i0;
        for (; i + 8 <= e; i += 8) {
            DECT2_VEC_STORE(c, pr); DECT2_VEC_STORE(s, pi);
            const float* u = x + 2 * i;
            float* v = y + 2 * i;
            for (int k = 0; k < 8; k++) {
                const float re = u[2 * k], im = u[2 * k + 1];
                v[2 * k] = re * c[k] - im * s[k];
                v[2 * k + 1] = re * s[k] + im * c[k];
            }
            const Vec8f t = pr * cr - pi * ci;
            pi = pr * ci + pi * cr;
            pr = t;
        }
        DECT2_VEC_STORE(c, pr); DECT2_VEC_STORE(s, pi);
        for (int k = 0; i < e; i++, k++) {
            const float re = x[2 * i], im = x[2 * i + 1];
            y[2 * i] = re * c[k] - im * s[k];
            y[2 * i + 1] = re * s[k] + im * c[k];
        }
    }
}
}  // namespace

DECT2_AVX2_DISPATCH(void, rotate, (const cf32* in, size_t n, double phase, double step, cf32* out), (in, n, phase, step, out))

// The matched filter in few taps: row p has the taps for an instant p / kPhases of a sample after the one in the middle. Of all filters of this
// length it is the one whose output is nearest to that of the root raised cosine without end (least squares), for the signal itself, noise 5 dB
// under it and a neighbouring carrier 7 dB over it, from 0.7 of the symbol rate on (the next transponder begins at 0.65). Its 16 taps at 48
// Msample/s lose 0.002 dB, and 0.005 dB beside a neighbour 20 dB stronger; a taper keeps the neighbour out less well.
static void designMatched(double sps, int taps, int row, std::vector<float>& bank) {
    constexpr int kF = 256;                       // frequencies from 0 to half the sample rate
    const size_t n = (size_t)taps;
    const double df = 0.5 * sps / kF;             // in symbol rates
    std::vector<double> w(kF), d(kF), cs(kF), l(n * n), r(n), b(n);
    for (int k = 0; k < kF; k++) {
        const double f = (k + 0.5) * df, u = (f - 0.5 * (1 - kRollOff)) / kRollOff;
        const double sig = u <= 0 ? 1.0 : u >= 1 ? 0.0 : 0.5 * (1 + std::cos(dect2::math::kPi * u));
        w[(size_t)k] = sig + 0.316 + (f > 0.7 ? 5.0 : 0.0);
        d[(size_t)k] = w[(size_t)k] * std::sqrt(sig);
        cs[(size_t)k] = 2 * dect2::math::kPi * f / sps;     // the turn in one sample
    }
    for (size_t i = 0; i < n; i++) for (int k = 0; k < kF; k++) r[i] += w[(size_t)k] * std::cos(cs[(size_t)k] * (double)i);
    for (size_t i = 0; i < n; i++)                // Cholesky: l l' = the matrix r[|i - j|]
        for (size_t j = 0; j <= i; j++) {
            double v = r[i - j];
            for (size_t k = 0; k < j; k++) v -= l[i * n + k] * l[j * n + k];
            l[i * n + j] = i == j ? std::sqrt(v) : v / l[j * n + j];
        }
    bank.assign((size_t)(kPhases * row), 0.f);
    for (int p = 0; p < kPhases; p++) {
        std::fill(b.begin(), b.end(), 0.0);
        const double first = (double)p / kPhases + (taps / 2 - 1);    // tap 0, in samples from the middle
        for (size_t k = 0; k < kF; k++) {
            if (d[k] == 0) continue;
            const double turn = 2 * std::cos(cs[k]);
            double y = d[k] * std::cos(cs[k] * first), before = d[k] * std::cos(cs[k] * (first + 1));
            for (size_t i = 0; i < n; i++) { b[i] += y; const double next = turn * y - before; before = y; y = next; }
        }
        for (size_t i = 0; i < n; i++) { for (size_t k = 0; k < i; k++) b[i] -= l[i * n + k] * b[k]; b[i] /= l[i * n + i]; }
        for (size_t i = n; i-- > 0;) { for (size_t k = i + 1; k < n; k++) b[i] -= l[k * n + i] * b[k]; b[i] /= l[i * n + i]; }
        for (size_t i = 0; i < n; i++) bank[(size_t)(p * row) + i] = (float)b[i];
    }
}

void MixIn::setFrequency(double hz) {
    step_ = 2 * dect2::math::kPi * hz / fs_;
    for (int k = 0; k < kLen; k++) { tc_[k] = (float)std::cos(k * step_); ts_[k] = -(float)std::sin(k * step_); }
}

void MixIn::process(const cf32* x, size_t n, dvbs::SplitBuf& out) {
    const auto usable = [](cf32 v) { return std::fabs(v.real()) <= kMaxIn && std::fabs(v.imag()) <= kMaxIn ? v : cf32(0, 0); };
    if (!started_ && n) {                         // the mean starts at that of the first call
        double a = 0, b = 0;
        for (size_t i = 0; i < n; i++) { const cf32 v = usable(x[i]); a += v.real(); b += v.imag(); }
        dcRe_ = (float)(a / (double)n); dcIm_ = (float)(b / (double)n);
        started_ = true;
    }
    const size_t base = out.size();
    out.resize(base + n);
    // the turn goes on from block to block by a product, afresh in every call
    const double cStep = std::cos(kLen * step_), sStep = -std::sin(kLen * step_);
    double c = std::cos(phase_), s = -std::sin(phase_);
    phase_ = std::remainder(phase_ + (double)n * step_, 2 * dect2::math::kPi);
    for (size_t i = 0; i < n; i += kLen) {
        const size_t m = std::min(n - i, (size_t)kLen);
        float sum[2];
        MixArgs g{reinterpret_cast<const float*>(x + i), m, dcRe_, dcIm_, (float)c, (float)s, tc_, ts_,
                  out.re.data() + base + i, out.im.data() + base + i, sum, step_ != 0};
        if (!mixBlock(g)) {
            cf32 held[kLen];
            for (size_t k = 0; k < m; k++) held[k] = usable(x[i + k]);
            g.x = reinterpret_cast<const float*>(held);
            mixBlock(g);
        }
        dcRe_ += (sum[0] / (float)m - dcRe_) * kMean;
        dcIm_ += (sum[1] / (float)m - dcIm_) * kMean;
        const double t = c * cStep - s * sStep;
        s = c * sStep + s * cStep;
        c = t;
    }
}

void Front::configure(double fs, double centerHz) {
    mix_.configure(fs, centerHz);
    int k = 0;   // halved while at least three samples a symbol remain
    while (fs / (double)(1 << (k + 1)) >= 3.0 * kSymbolRate && k < 8) k++;
    hb_.assign((size_t)k, dvbs::Halfband());
    stage_.assign((size_t)k + 1, dvbs::SplitBuf());
    sps_ = fs / (double)(1 << k) / kSymbolRate;
    fours_ = std::clamp((int)std::ceil(kSpanSyms * sps_ / 4), kMinFours, kMaxFours);
    taps_ = 4 * fours_;
    designMatched(sps_, taps_, (fours_ + 1) / 2 * 8, bank_);
    reset();
}

Front::Matched Front::matched() const { return {bank_.data(), kPhases, taps_, (int)(bank_.size() / kPhases), sps_}; }

void Front::reset() {
    mix_.reset();
    for (auto& h : hb_) h.reset();
    buf_.clear();
    buf_.resize((size_t)taps_);                // silence before the first sample
    t_ = taps_;
    integ_ = corr_ = 0;
    prevRe_ = prevIm_ = 0; power_ = 0;
    count_ = 0;
    setTracking(false);
}

void Front::setLoop(double bnT) {
    const double zeta = 0.707, kd = 3.1 * kRollOff;   // kd: the detector's slope
    const double th = bnT / (zeta + 1.0 / (4.0 * zeta)), d = 1.0 + 2.0 * zeta * th + th * th;
    kp_ = 4.0 * zeta * th / d / kd;
    ki_ = 4.0 * th * th / d / kd;
}

void Front::setTracking(bool on) {
    tracking_ = on;
    dense_ = on ? kDenseSyms : 0;
    middle_ = 0;
    setLoop(on ? kBnDense : kBnSearch);
}

void Front::process(const cf32* x, std::vector<cf32>& out) {
    if (hb_.empty()) {
        mix_.process(x, kIn, buf_);
    } else {
        stage_[0].clear();
        mix_.process(x, kIn, stage_[0]);
        for (size_t k = 0; k < hb_.size(); k++) {
            dvbs::SplitBuf& to = k + 1 == hb_.size() ? buf_ : stage_[k + 1];
            if (&to != &buf_) to.clear();
            hb_[k].process(stage_[k], stage_[k].size(), to);
        }
    }
    symbols(out);
}

void Front::symbols(std::vector<cf32>& out) {
    switch (fours_) {
    case 4: return symbolsOf<4>(out);
    case 5: return symbolsOf<5>(out);
    case 6: return symbolsOf<6>(out);
    case 7: return symbolsOf<7>(out);
    case 8: return symbolsOf<8>(out);
    case 9: return symbolsOf<9>(out);
    case 10: return symbolsOf<10>(out);
    case 11: return symbolsOf<11>(out);
    case 12: return symbolsOf<12>(out);
    case 13: return symbolsOf<13>(out);
    case 14: return symbolsOf<14>(out);
    default: return symbolsOf<kMaxFours>(out);
    }
}

template <int NV> void Front::symbolsOf(std::vector<cf32>& out) {
    const float* xr = buf_.re.data();
    const float* xi = buf_.im.data();
    const double lim = (double)buf_.size() - (kRow<NV> - taps_ / 2) - 1;
    const size_t base = out.size();
    // the step never falls to half a symbol (the correction is held below), which bounds the number of symbols
    out.resize(base + (size_t)(std::max(0.0, lim - t_) / (0.5 * sps_)) + kBlock * kHeld);
    float* o = reinterpret_cast<float*>(out.data() + base);
    size_t made = 0;
    for (;;) {
        const int run = tracking_ ? kHeld : 1, held = run * kBlock;
        const bool every = !tracking_ || dense_ > 0;
        const double step = sps_ * (1.0 - corr_);
        if (!(t_ + held * step < lim)) break;
        const float inv = power_ > 0 ? 1.f / std::max(power_, 1e-24f) : 0.f, gain = std::sqrt(inv);
        const double one = (double)(1ll << kPosBits);
        int64_t at = (int64_t)((t_ + 0.5 / kPhases) * one);
        const int64_t adv = (int64_t)(step * one);
        float sum = 0, pw = 0;
        for (int b = 0; b < run; b++) {
            dvbs::InterpBlock y;
            strobes8<NV>(bank_.data(), xr, xi, at, adv, y.v[0], y.v[1]);
            float* sy = o + 2 * made;
            if (every || b == 0) {
                strobes8<NV>(bank_.data(), xr, xi, at - adv / 2, adv, y.v[2], y.v[3]);
                const dvbs::GardnerSum g = dvbs::gardner8(y, prevRe_, prevIm_, inv, gain, sy);
                sum += g.err; pw += g.power;
                for (int k = 0; k < 2 * kBlock; k++) sy[k] = bounded(sy[k]);
            } else {
                for (int k = 0; k < kBlock; k++) { sy[2 * k] = bounded(y.v[0][k] * gain); sy[2 * k + 1] = bounded(y.v[1][k] * gain); }
            }
            prevRe_ = y.v[0][kBlock - 1]; prevIm_ = y.v[1][kBlock - 1];
            at += kBlock * adv;
            made += kBlock;
        }
        t_ += held * step;
        const int looked = every ? held : kBlock;
        pw /= (float)looked;
        if (count_ < 4096) power_ += (pw - power_) * (float)held / (float)(count_ + (uint64_t)held);     // the mean so far
        else power_ += (std::min(pw, 16.f * power_ + 1e-20f) - power_) * (float)held / 4096.f;            // one wild sample does not move it far
        const double e = sum / (float)looked;
        if (count_) {                                             // (the first block has no power to go by)
            integ_ += ki_ * e * held;
            corr_ = kp_ * e + integ_;
            if (!(std::fabs(corr_) < 0.4)) { corr_ = 0; integ_ = 0; }
        }
        count_ += (uint64_t)held;
        // a quarter of the looks needs at most a quarter of the bandwidth for the same jitter; at a tenth the reception is as good as with
        // all the looks, and the loop still follows several kHz of clock movement
        if (dense_ > 0) { if ((dense_ -= held) <= 0) { setLoop(kBnMiddle); middle_ = kMiddleSyms; } }
        else if (middle_ > 0 && (middle_ -= held) <= 0) setLoop(kBnTrack);
    }
    out.resize(base + made);
    const int64_t drop = (int64_t)t_ - taps_;
    if (drop > 0) { buf_.eraseFront((size_t)drop); t_ -= (double)drop; }
}

}  // namespace isdbs
}  // namespace dect2
