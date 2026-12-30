// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-S receiver front end, see isdbs_front.h.
#include "isdbs_front.h"
#include "../dvbs/dvbs_simd.h"
#include "dect2/dvbs/dvbs_gen.h"     // rrcAt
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
constexpr int kBlock = 8, kHeld = 4;         // tracking: one correction for kHeld blocks of kBlock symbols
constexpr int kDenseSyms = 2 * kFrameSyms;   // the slow loop starts with the detector on every symbol for this long ...
constexpr int kMiddleSyms = 4 * kFrameSyms;  // ... and narrows once more this long after that
// Loop bandwidths times the symbol period. Searching: at 0.01 the noise near the threshold made the loop slip a symbol in every eighth
// search window (QPSK 1/2 at 3 dB; BPSK at 0.6 dB: three of four), the two headers were no longer one frame apart and the signal was
// missed; at 0.005 none of 300 did, and a clock 1000 ppm off is still followed. Tracking,
// narrowing in steps: what the wider loop left in the integrator must not become a slip.
constexpr double kBnSearch = 0.005, kBnDense = 0.002, kBnMiddle = 0.0006, kBnTrack = 0.0002;

DECT2_SIMD_BODY bool allUsableBody(const float* x, size_t n) {
    unsigned bad = 0;
    for (size_t i = 0; i < n; i++) bad |= (unsigned)!(std::fabs(x[i]) <= kMaxIn);
    return !bad;
}
DECT2_AVX2_DISPATCH(bool, allUsable, (const float* x, size_t n), (x, n))

// Eight filter outputs: re[k], im[k] = the taps of row q[k] mod kPhases against xr, xi around the sample position q[k] / kPhases
inline void strobes8Plain(const float* bank, int taps, const float* xr, const float* xi, const int64_t* q, float* re, float* im) {
    typedef float V4f __attribute__((vector_size(16)));
    const auto get = [](const float* f) { V4f r; std::memcpy(&r, f, 16); return r; };
    for (int k = 0; k < 8; k++) {
        const float* h = bank + (q[k] & (kPhases - 1)) * taps;
        const int64_t at = (q[k] >> 8) - taps / 2 + 1;
        const float* r = xr + at;
        const float* i = xi + at;
        V4f a = {}, b = {}, c = {}, d = {};
        for (int j = 0; j < taps; j += 8) {
            const V4f h0 = get(h + j), h1 = get(h + j + 4);
            a += h0 * get(r + j); b += h1 * get(r + j + 4);
            c += h0 * get(i + j); d += h1 * get(i + j + 4);
        }
        a += b; c += d;
        re[k] = (a[0] + a[2]) + (a[1] + a[3]);
        im[k] = (c[0] + c[2]) + (c[1] + c[3]);
    }
}
#if defined(DVBS_AVX2_DOT)
DECT2_AVX2_TARGET void strobes8Avx2(const float* bank, int taps, const float* xr, const float* xi, const int64_t* q, float* re, float* im) {
    for (int g = 0; g < 8; g += 2) {
        __m256 s[4];
        for (int k = 0; k < 2; k++) {
            const float* h = bank + (q[g + k] & (kPhases - 1)) * taps;
            const int64_t at = (q[g + k] >> 8) - taps / 2 + 1;
            const float* r = xr + at;
            const float* i = xi + at;
            const __m256 h0 = _mm256_loadu_ps(h);
            __m256 a = _mm256_mul_ps(h0, _mm256_loadu_ps(r)), b = _mm256_mul_ps(h0, _mm256_loadu_ps(i));
            for (int j = 8; j < taps; j += 8) {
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
inline void strobes8(const float* bank, int taps, const float* xr, const float* xi, const int64_t* q, float* re, float* im) {
#if defined(DVBS_NEON) && defined(__aarch64__)
    for (int g = 0; g < 8; g += 4) {
        float32x4_t s[8];
        for (int k = 0; k < 4; k++) {
            const float* h = bank + (q[g + k] & (kPhases - 1)) * taps;
            const int64_t at = (q[g + k] >> 8) - taps / 2 + 1;
            const float* r = xr + at;
            const float* i = xi + at;
            const float32x4_t h0 = vld1q_f32(h), h1 = vld1q_f32(h + 4);
            float32x4_t a = vmulq_f32(h0, vld1q_f32(r)), b = vmulq_f32(h1, vld1q_f32(r + 4));
            float32x4_t c = vmulq_f32(h0, vld1q_f32(i)), d = vmulq_f32(h1, vld1q_f32(i + 4));
            for (int j = 8; j < taps; j += 8) {
                const float32x4_t p = vld1q_f32(h + j), w = vld1q_f32(h + j + 4);
                a = vfmaq_f32(a, p, vld1q_f32(r + j)); b = vfmaq_f32(b, w, vld1q_f32(r + j + 4));
                c = vfmaq_f32(c, p, vld1q_f32(i + j)); d = vfmaq_f32(d, w, vld1q_f32(i + j + 4));
            }
            s[k] = vaddq_f32(a, b); s[4 + k] = vaddq_f32(c, d);
        }
        vst1q_f32(re + g, vpaddq_f32(vpaddq_f32(s[0], s[1]), vpaddq_f32(s[2], s[3])));
        vst1q_f32(im + g, vpaddq_f32(vpaddq_f32(s[4], s[5]), vpaddq_f32(s[6], s[7])));
    }
#else
#if defined(DVBS_AVX2_DOT)
    if (cpuHasAvx2()) return strobes8Avx2(bank, taps, xr, xi, q, re, im);
#endif
    strobes8Plain(bank, taps, xr, xi, q, re, im);
#endif
}

DECT2_SIMD_BODY void clampAllBody(float* x, size_t n) {
    for (size_t i = 0; i < n; i++) { float v = x[i]; v = v < kMaxOut ? v : kMaxOut; x[i] = v > -kMaxOut ? v : -kMaxOut; }
}
DECT2_AVX2_DISPATCH(void, clampAll, (float* x, size_t n), (x, n))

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

void Front::configure(double fs, double centerHz) {
    mix_.configure(fs, centerHz);
    int k = 0;   // halved while at least three samples a symbol remain
    while (fs / (double)(1 << (k + 1)) >= 3.0 * kSymbolRate && k < 8) k++;
    hb_.assign((size_t)k, dvbs::Halfband());
    stage_.assign((size_t)k + 1, dvbs::SplitBuf());
    sps_ = fs / (double)(1 << k) / kSymbolRate;
    taps_ = dvbs::PolyResampler::matchedTaps(0.5 * sps_, 6);   // six symbols on each side
    bank_.resize((size_t)kPhases * (size_t)taps_);
    for (int p = 0; p < kPhases; p++)
        for (int i = 0; i < taps_; i++)
            bank_[(size_t)(p * taps_ + i)] = (float)(dvbs::rrcAt(((double)p / kPhases + (taps_ / 2 - 1 - i)) / sps_, kRollOff) / sps_);
    reset();
}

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

void Front::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    if (!allUsable(reinterpret_cast<const float*>(x), 2 * n)) {
        clean_.assign(x, x + n);
        for (cf32& v : clean_) if (!(std::fabs(v.real()) <= kMaxIn && std::fabs(v.imag()) <= kMaxIn)) v = cf32(0, 0);
        x = clean_.data();
    }
    if (hb_.empty()) {
        mix_.process(x, n, buf_);
    } else {
        stage_[0].clear();
        mix_.process(x, n, stage_[0]);
        for (size_t k = 0; k < hb_.size(); k++) {
            dvbs::SplitBuf& to = k + 1 == hb_.size() ? buf_ : stage_[k + 1];
            if (&to != &buf_) to.clear();
            hb_[k].process(stage_[k], stage_[k].size(), to);
        }
    }
    symbols(out);
}

void Front::symbols(std::vector<cf32>& out) {
    const float* xr = buf_.re.data();
    const float* xi = buf_.im.data();
    const double lim = (double)buf_.size() - taps_ / 2 - 1;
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
        const double first = t_ * kPhases + 0.5, adv = step * kPhases;
        float sum = 0, pw = 0;
        for (int b = 0; b < run; b++) {
            dvbs::InterpBlock y;
            int64_t q[8];
            for (int k = 0; k < kBlock; k++) q[k] = (int64_t)(first + (b * kBlock + k) * adv);
            strobes8(bank_.data(), taps_, xr, xi, q, y.v[0], y.v[1]);
            float* sy = o + 2 * made;
            if (every || b == 0) {
                const int64_t h = (int64_t)(0.5 * adv);
                for (int k = 0; k < kBlock; k++) q[k] -= h;
                strobes8(bank_.data(), taps_, xr, xi, q, y.v[2], y.v[3]);
                const dvbs::GardnerSum g = dvbs::gardner8(y, prevRe_, prevIm_, inv, gain, sy);
                sum += g.err; pw += g.power;
            } else {
                for (int k = 0; k < kBlock; k++) { sy[2 * k] = y.v[0][k] * gain; sy[2 * k + 1] = y.v[1][k] * gain; }
            }
            prevRe_ = y.v[0][kBlock - 1]; prevIm_ = y.v[1][kBlock - 1];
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
    clampAll(o, 2 * made);
    out.resize(base + made);
    const int64_t drop = (int64_t)t_ - taps_;
    if (drop > 0) { buf_.eraseFront((size_t)drop); t_ -= (double)drop; }
}

}  // namespace isdbs
}  // namespace dect2
