// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frequency-domain channeliser for several LoRa channels of one wide capture: one forward FFT of the input (overlap-save) shared by all
// channels; per channel only a small inverse FFT of the bins around its centre (the decimation) with a smooth band-pass on them.
// STOP: a change here also needs a run of the full mesh rates test, which ctest does not run: test_mesh_rates --full
// (tests/mesh/test_mesh_rates.cpp).
#include "dect2/mesh/mesh_lora.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include "dect2/common/mathconst.h"

namespace dect2 {
namespace lora {

namespace {
using dect2::math::kPi;
using cd = std::complex<double>;
int ilog2(int x) { int l = 0; while ((1 << l) < x) l++; return l; }

// The loops over every sample and every bin, four floats at a time (GCC does not vectorise them at -O2; eight are slow outside AVX2).
typedef float Vec4f __attribute__((vector_size(16)));
inline Vec4f load4(const float* p) { Vec4f v; std::memcpy(&v, p, sizeof v); return v; }
inline void store4(float* p, Vec4f v) { std::memcpy(p, &v, sizeof v); }
inline Vec4f evens(Vec4f a, Vec4f b) { return __builtin_shufflevector(a, b, 0, 2, 4, 6); }
inline Vec4f odds(Vec4f a, Vec4f b) { return __builtin_shufflevector(a, b, 1, 3, 5, 7); }

// n a multiple of 4
void splitSamples(const cf32* x, float* re, float* im, int n) {
    const float* p = reinterpret_cast<const float*>(x);
    for (int j = 0; j < n; j += 4) {
        const Vec4f a = load4(p + 2 * j), b = load4(p + 2 * j + 4);
        store4(re + j, evens(a, b)); store4(im + j, odds(a, b));
    }
}
void weighBins(const float* xr, const float* xi, const float* h, float* re, float* im, int n) {
    int j = 0;
    for (; j + 4 <= n; j += 4) {
        const Vec4f w = load4(h + j);
        store4(re + j, load4(xr + j) * w); store4(im + j, load4(xi + j) * w);
    }
    for (; j < n; j++) { re[j] = xr[j] * h[j]; im[j] = xi[j] * h[j]; }
}
// 16 samples times the phasors (gr + i gi) x (tr + i ti)[l]
void turn16(const float* re, const float* im, float gr, float gi, const float* tr, const float* ti, float* out) {
    for (int l = 0; l < 16; l += 4) {
        const Vec4f a = load4(tr + l), b = load4(ti + l), yr = load4(re + l), yi = load4(im + l);
        const Vec4f zr = gr * a - gi * b, zi = gr * b + gi * a;
        const Vec4f pr = yr * zr - yi * zi, pi = yr * zi + yi * zr;
        store4(out + 2 * l, __builtin_shufflevector(pr, pi, 0, 4, 1, 5)); store4(out + 2 * l + 4, __builtin_shufflevector(pr, pi, 2, 6, 3, 7));
    }
}
} // namespace

struct FdChannelizer::Chan {
    Spec spec;
    int D = 1, Mc = 0, lc = 0;
    int64_t kc = 0;             // centre bin of the wideband FFT
    double fr = 0;              // the channel centre's distance from that bin, Hz
    double outRate = 0;
    std::vector<float> H;       // response on the Mc bins, FFT order, scaled by 1 / M
    std::vector<float> re, im;  // work (Mc)
    int64_t outN = 0;           // output samples produced so far
    float tr[16] = {}, ti[16] = {};   // residual-frequency mixer: table of the 16 lanes
    std::vector<cf32> gt;       // and the turn of every group of 16 against the segment's first
};

FdChannelizer::FdChannelizer(double inRate, const std::vector<Spec>& chans) : inRate_(inRate) {
    // decimations are powers of two (the channel's inverse FFT is M / D bins) giving 2 to 4 samples per chip
    double bwMin = 1e30;
    int dMax = 1;
    for (const Spec& s : chans) {
        Chan c;
        c.spec = s;
        int D = 1;
        while (inRate / (2.0 * D) >= 2.0 * s.bwHz * (1 - 1e-9)) D *= 2;   // the rate stays at 2 bandwidths or more
        c.D = D;
        c.outRate = inRate / D;
        dMax = std::max(dMax, D);
        bwMin = std::min(bwMin, s.bwHz);
        ch_.push_back(std::move(c));
    }
    // overlap: the band-pass's transition is 0.3 bw wide: its response dies out within about 5 / (0.3 bw) seconds each side
    int half = (int)std::ceil(5.0 * inRate / (0.3 * bwMin));
    int O = 2;
    while (O < 2 * half || O < 2 * dMax) O *= 2;
    int M = 4096;
    while (M < 8 * O) M *= 2;
    M_ = M; O_ = O; H_ = M - O; lm_ = ilog2(M);
    for (Chan& c : ch_) {
        c.Mc = M / c.D; c.lc = ilog2(c.Mc);
        const double binHz = inRate / M;
        c.kc = (int64_t)std::llround(c.spec.offsetHz / binHz);
        c.fr = c.spec.offsetHz - (double)c.kc * binHz;
        const double margin = std::min(25e3, 0.4 * c.spec.bwHz);
        const double fp = 0.5 * c.spec.bwHz + margin;
        const double fs = std::min(fp + 0.3 * c.spec.bwHz, 0.5 * c.outRate - binHz);
        c.H.assign((size_t)c.Mc, 0.f);
        for (int j = -c.Mc / 2; j < c.Mc / 2; j++) {
            // the response is centred on the channel's true centre (bins are on a grid): distance of bin j from it
            const double f = std::fabs((double)j * binHz - c.fr);
            double a = 0;
            if (f <= fp) a = 1;
            else if (f < fs) a = 0.5 * (1 + std::cos(kPi * (f - fp) / (fs - fp)));
            c.H[(size_t)((j + c.Mc) % c.Mc)] = (float)(a / M);
        }
        c.re.assign((size_t)c.Mc, 0.f); c.im.assign((size_t)c.Mc, 0.f);
        const double w = -2 * kPi * c.fr / c.outRate;
        for (int l = 0; l < 16; l++) { const cd t = std::polar(1.0, w * l); c.tr[l] = (float)t.real(); c.ti[l] = (float)t.imag(); }
        for (int k0 = 0; k0 < H_ / c.D; k0 += 16) c.gt.push_back((cf32)std::polar(1.0, std::fmod(w * k0, 2 * kPi)));
    }
    reset();
}

FdChannelizer::~FdChannelizer() = default;

void FdChannelizer::reset() {
    in_.assign((size_t)O_ / 2, cf32(0, 0));
    inBase_ = -(int64_t)O_ / 2;
    block_ = 0;
    for (Chan& c : ch_) c.outN = 0;
    xr_.assign((size_t)M_, 0.f); xi_.assign((size_t)M_, 0.f);
}

size_t FdChannelizer::channels() const { return ch_.size(); }
double FdChannelizer::outRate(size_t i) const { return ch_[i].outRate; }
int FdChannelizer::decim(size_t i) const { return ch_[i].D; }

void FdChannelizer::process(const cf32* x, size_t n, const std::vector<ChanBuf*>& out) {
    in_.insert(in_.end(), x, x + n);
    for (;;) {
        const int64_t s = block_ * (int64_t)H_ - O_ / 2;          // first input sample of this segment
        const int64_t rel = s - inBase_;
        if (rel + M_ > (int64_t)in_.size()) break;
        const cf32* seg = in_.data() + rel;
        splitSamples(seg, xr_.data(), xi_.data(), M_);
        fftSplit(xr_.data(), xi_.data(), lm_, false);
        for (size_t ci = 0; ci < ch_.size(); ci++) {
            Chan& c = ch_[ci];
            const int half = c.Mc / 2;
            // bins kc - half .. kc + half - 1 into FFT order of the small transform
            for (int j = -half; j < half;) {
                int64_t k = (c.kc + j) % M_;
                if (k < 0) k += M_;
                const size_t t = (size_t)(j < 0 ? j + c.Mc : j);
                const int run = (int)std::min<int64_t>((j < 0 ? 0 : half) - j, M_ - k);   // up to where either index wraps
                weighBins(xr_.data() + k, xi_.data() + k, c.H.data() + t, c.re.data() + t, c.im.data() + t, run);
                j += run;
            }
            fftSplit(c.re.data(), c.im.data(), c.lc, true);
            // valid outputs: segment samples O/2 .. O/2 + H - 1 (input samples block x H ..), every D-th
            const int first = (O_ / 2) / c.D, cnt = H_ / c.D;
            std::vector<cf32>& tmp = tmp_;
            tmp.resize((size_t)cnt);
            const double wl = -2 * kPi * c.fr / c.outRate;
            // the bin shift by kc restarts its phase at every segment: add back kc x (segment start) / M cycles
            int64_t sm = s % M_; if (sm < 0) sm += M_;
            int64_t km = c.kc % M_; if (km < 0) km += M_;
            const double phb = -2 * kPi * (double)((km * sm) % M_) / (double)M_;
            const cd g0 = std::polar(1.0, std::fmod(wl * (double)c.outN, 2 * kPi) + phb);
            const float g0r = (float)g0.real(), g0i = (float)g0.imag();
            for (int k0 = 0; k0 < cnt; k0 += 16) {
                const cf32 q = c.gt[(size_t)(k0 / 16)];
                const float gr = g0r * q.real() - g0i * q.imag(), gi = g0r * q.imag() + g0i * q.real();
                const int m = std::min(16, cnt - k0);
                if (m == 16) { turn16(c.re.data() + first + k0, c.im.data() + first + k0, gr, gi, c.tr, c.ti, reinterpret_cast<float*>(tmp.data() + k0)); continue; }
                for (int l = 0; l < m; l++) {
                    const float zr = gr * c.tr[l] - gi * c.ti[l], zi = gr * c.ti[l] + gi * c.tr[l];
                    const float yr = c.re[(size_t)(first + k0 + l)], yi = c.im[(size_t)(first + k0 + l)];
                    tmp[(size_t)(k0 + l)] = cf32(yr * zr - yi * zi, yr * zi + yi * zr);
                }
            }
            c.outN += cnt;
            out[ci]->append(tmp.data(), (size_t)cnt);
        }
        block_++;
        // forget what no later segment needs
        const int64_t keepFrom = block_ * (int64_t)H_ - O_ / 2;
        const int64_t drop = keepFrom - inBase_;
        if (drop > 0 && drop >= (int64_t)(1 << 16)) { in_.erase(in_.begin(), in_.begin() + drop); inBase_ += drop; }
    }
    // keep memory bounded when no block completes for a while (never more than one segment is pending)
}

} // namespace lora
} // namespace dect2
