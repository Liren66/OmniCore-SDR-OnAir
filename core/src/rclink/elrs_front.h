// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ExpressLRS on every hop channel at once. One Fourier transform of the capture serves all channels (overlap-save, as lora::FdChannelizer), eight
// channels at a time from there on. Each spreading factor is looked for in both polarities in windows of two symbols, so far apart that every preamble
// holds at least one of them whole: the de-chirped window of a preamble is one line. A line that goes on in the two symbols before or after it starts the
// full demodulator (lora::Demod), from kept samples before the preamble. Every decision is made at fixed sample numbers: the size of the blocks fed
// does not matter.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include "dect2/mesh/mesh_lora.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>
#include <vector>

namespace dect2::rclink {

// Fourier transform (Stockham, radix 4) of eight signals at once: n vectors in re, im; the result is in re, im or, when true is returned, in tr, ti.
// tw: for every pass and p the factors w, w^2, w^3 (re, im)
DECT2_SIMD_BODY bool fft8Body(float* re, float* im, float* tr, float* ti, const float* tw, int n) {
    bool other = false;
    int s = 1;
    for (; n >= 4; n /= 4, s *= 4) {
        const int m = n / 4;
        for (int p = 0; p < m; p++, tw += 6) {
            const float w0 = tw[0], w1 = tw[1], w2 = tw[2], w3 = tw[3], w4 = tw[4], w5 = tw[5];
            for (int q = 0; q < s; q++) {
                const int o = (q + s * p) * 8, k = s * m * 8;
                Vec8f ar, ai, br, bi, cr, ci, dr, di;
                DECT2_VEC_LOAD(ar, re + o); DECT2_VEC_LOAD(br, re + o + k); DECT2_VEC_LOAD(cr, re + o + 2 * k); DECT2_VEC_LOAD(dr, re + o + 3 * k);
                DECT2_VEC_LOAD(ai, im + o); DECT2_VEC_LOAD(bi, im + o + k); DECT2_VEC_LOAD(ci, im + o + 2 * k); DECT2_VEC_LOAD(di, im + o + 3 * k);
                const Vec8f sr = ar + cr, si = ai + ci, er = ar - cr, ei = ai - ci, ur = br + dr, ui = bi + di, vr = br - dr, vi = bi - di;
                const Vec8f y0r = sr + ur, y0i = si + ui, xr = er + vi, xi = ei - vr, zr = sr - ur, zi = si - ui, wr = er - vi, wi = ei + vr;
                const Vec8f y1r = xr * w0 - xi * w1, y1i = xr * w1 + xi * w0, y2r = zr * w2 - zi * w3, y2i = zr * w3 + zi * w2,
                            y3r = wr * w4 - wi * w5, y3i = wr * w5 + wi * w4;
                const int t = (q + 4 * s * p) * 8, j = s * 8;
                DECT2_VEC_STORE(tr + t, y0r); DECT2_VEC_STORE(tr + t + j, y1r); DECT2_VEC_STORE(tr + t + 2 * j, y2r); DECT2_VEC_STORE(tr + t + 3 * j, y3r);
                DECT2_VEC_STORE(ti + t, y0i); DECT2_VEC_STORE(ti + t + j, y1i); DECT2_VEC_STORE(ti + t + 2 * j, y2i); DECT2_VEC_STORE(ti + t + 3 * j, y3i);
            }
        }
        std::swap(re, tr); std::swap(im, ti); other = !other;
    }
    if (n == 2) {
        for (int q = 0; q < s; q++) {
            Vec8f ar, ai, br, bi;
            DECT2_VEC_LOAD(ar, re + q * 8); DECT2_VEC_LOAD(ai, im + q * 8); DECT2_VEC_LOAD(br, re + (q + s) * 8); DECT2_VEC_LOAD(bi, im + (q + s) * 8);
            const Vec8f sr = ar + br, si = ai + bi, dr = ar - br, di = ai - bi;
            DECT2_VEC_STORE(tr + q * 8, sr); DECT2_VEC_STORE(ti + q * 8, si); DECT2_VEC_STORE(tr + (q + s) * 8, dr); DECT2_VEC_STORE(ti + (q + s) * 8, di);
        }
        other = !other;
    }
    return other;
}
DECT2_AVX2_DISPATCH(inline bool, fft8, (float* re, float* im, float* tr, float* ti, const float* tw, int n), (re, im, tr, ti, tw, n))

// The strongest line of eight spectra over their mean, also half way between two bins (there the two bins have opposite signs)
DECT2_SIMD_BODY void peak8Body(const float* re, const float* im, int n, float* q) {
    Vec8f sum = {}, top = {}, pr, pi;
    DECT2_VEC_LOAD(pr, re + (n - 1) * 8); DECT2_VEC_LOAD(pi, im + (n - 1) * 8);
    for (int k = 0; k < n; k++) {
        Vec8f r, i;
        DECT2_VEC_LOAD(r, re + k * 8); DECT2_VEC_LOAD(i, im + k * 8);
        const Vec8f a = r * r + i * i, dr = r - pr, di = i - pi, b = (dr * dr + di * di) * 0.5f;
        sum += a;
        top = a > top ? a : top; top = b > top ? b : top;
        pr = r; pi = i;
    }
    for (int l = 0; l < 8; l++) q[l] = top[l] * (float)n / (sum[l] + 1e-20f);
}
DECT2_AVX2_DISPATCH(inline void, peak8, (const float* re, const float* im, int n, float* q), (re, im, n, q))

// eight signals times one: (a + jb) (c + jd), d with the sign given
DECT2_SIMD_BODY void dechirp8Body(const float* a, const float* b, const float* c, const float* d, float sg, int n, int mask, float* re, float* im) {
    for (int k = 0; k < n; k++) {
        const float cr = c[k & mask], ci = sg * d[k & mask];
        Vec8f x, y;
        DECT2_VEC_LOAD(x, a + k * 8); DECT2_VEC_LOAD(y, b + k * 8);
        const Vec8f r = x * cr - y * ci, i = x * ci + y * cr;
        DECT2_VEC_STORE(re + k * 8, r); DECT2_VEC_STORE(im + k * 8, i);
    }
}
DECT2_AVX2_DISPATCH(inline void, dechirp8, (const float* a, const float* b, const float* c, const float* d, float sg, int n, int mask, float* re, float* im), (a, b, c, d, sg, n, mask, re, im))

// n outputs of eight channels, each turned by its own oscillator: p (at the block's start) x s[k / 16] x t[k % 16], all [..][8]
DECT2_SIMD_BODY void turn8Body(const float* a, const float* b, const float* p, const float* s, const float* t, int n, float* re, float* im) {
    Vec8f pr, pi, gr = {}, gi = {};
    DECT2_VEC_LOAD(pr, p); DECT2_VEC_LOAD(pi, p + 8);
    for (int k = 0; k < n; k++) {
        Vec8f x, y, c, d;
        if ((k & 15) == 0) { DECT2_VEC_LOAD(c, s + k); DECT2_VEC_LOAD(d, s + k + 8); gr = pr * c - pi * d; gi = pr * d + pi * c; }
        DECT2_VEC_LOAD(c, t + (k & 15) * 16); DECT2_VEC_LOAD(d, t + (k & 15) * 16 + 8);
        const Vec8f zr = gr * c - gi * d, zi = gr * d + gi * c;
        DECT2_VEC_LOAD(x, a + k * 8); DECT2_VEC_LOAD(y, b + k * 8);
        const Vec8f r = x * zr - y * zi, i = x * zi + y * zr;
        DECT2_VEC_STORE(re + k * 8, r); DECT2_VEC_STORE(im + k * 8, i);
    }
}
DECT2_AVX2_DISPATCH(inline void, turn8, (const float* a, const float* b, const float* p, const float* s, const float* t, int n, float* re, float* im), (a, b, p, s, t, n, re, im))

// n points of eight signals between their samples: point m0 + i lies at sample (m0 + i) x rho - base (a cubic through the four samples around it)
DECT2_SIMD_BODY void between8Body(const float* a, const float* b, int64_t m0, int n, double rho, int64_t base, float* re, float* im) {
    for (int k = 0; k < n; k++) {
        const double at = (double)(m0 + k) * rho;
        const int64_t i = (int64_t)at;
        const float f = (float)(at - (double)i);
        Vec8f x, y;
        const float* p = a + (i - base) * 8; const float* q = b + (i - base) * 8;
        if (i < 1) { x = Vec8f{}; y = x; }
        else if (f == 0) { DECT2_VEC_LOAD(x, p); DECT2_VEC_LOAD(y, q); }
        else {
            const float w[4] = {-f * (f - 1) * (f - 2) / 6, (f + 1) * (f - 1) * (f - 2) / 2, -(f + 1) * f * (f - 2) / 2, (f + 1) * f * (f - 1) / 6};
            x = Vec8f{}; y = x;
            for (int c = 0; c < 4; c++) { Vec8f u; DECT2_VEC_LOAD(u, p + (c - 1) * 8); x += u * w[c]; DECT2_VEC_LOAD(u, q + (c - 1) * 8); y += u * w[c]; }
        }
        DECT2_VEC_STORE(re + k * 8, x); DECT2_VEC_STORE(im + k * 8, y);
    }
}
DECT2_AVX2_DISPATCH(inline void, between8, (const float* a, const float* b, int64_t m0, int n, double rho, int64_t base, float* re, float* im), (a, b, m0, n, rho, base, re, im))

class ElrsFront {
public:
    struct Found { int channel; double timeSec; lora::RxFrame frame; };
    std::vector<Found> found;                 // finished frames, in the order they were found; the owner takes them
    uint64_t preambles = 0, starts = 0;       // preambles of the demodulators; how often one was started

    ElrsFront(double fs, const std::vector<double>& offsets, double bw, const std::vector<lora::Params>& ps) : fs_(fs), offsets_(offsets), ps_(ps) {
        using dect2::math::kPi;
        while (fs / (2.0 * D_) >= 2.0 * bw * (1 - 1e-9)) D_ *= 2;
        out_ = fs / D_; rho_ = out_ / bw;
        const int half = (int)std::ceil(5.0 * fs / (0.3 * bw));
        while (O_ < 2 * half || O_ < 2 * D_) O_ *= 2;
        M_ = std::max(4096, 8 * O_);
        while ((1 << lm_) < M_) lm_++;
        H_ = M_ - O_; Mc_ = M_ / D_; cnt_ = H_ / D_;
        G_ = ((int)offsets.size() + 7) / 8;
        xr_.assign((size_t)M_, 0.f); xi_ = xr_;
        twC_ = factors(Mc_);
        const size_t lanes = (size_t)G_ * 8;
        h_.assign(lanes * (size_t)Mc_, 0.f); bin_.assign(h_.size(), 0); kc_.assign(lanes, 0); fr_.assign(lanes, 0.0);
        s_.assign(lanes * 2 * (size_t)(cnt_ / 16 + 1), 0.f); t_.assign(lanes * 2 * 16, 0.f);
        const double binHz = fs / M_, fp = 0.5 * bw + std::min(25e3, 0.4 * bw), fe = std::min(fp + 0.3 * bw, 0.5 * out_ - binHz);
        edge_ = std::min(Mc_ / 2, (int)(fe / binHz) + 2);         // the bins the filter passes: from the middle to here, either side
        for (size_t c = 0; c < offsets.size(); c++) {
            const size_t g = c / 8, l = c % 8;
            kc_[c] = (int64_t)std::llround(offsets[c] / binHz);
            fr_[c] = offsets[c] - (double)kc_[c] * binHz;
            for (int j = -Mc_ / 2; j < Mc_ / 2; j++) {
                const double f = std::fabs(j * binHz - fr_[c]);
                const double a = f <= fp ? 1.0 : f < fe ? 0.5 * (1 + std::cos(kPi * (f - fp) / (fe - fp))) : 0.0;
                const size_t at = (g * (size_t)Mc_ + (size_t)((j + Mc_) % Mc_)) * 8 + l;
                h_[at] = (float)(a / M_);
                bin_[at] = (int)(((kc_[c] + j) % M_ + M_) % M_);
            }
            const double w = -2 * kPi * fr_[c] / out_;
            for (int k = 0; k < 16; k++) { const auto z = std::polar(1.0, w * k); float* p = t_.data() + g * 256 + k * 16 + l; p[0] = (float)z.real(); p[8] = (float)z.imag(); }
            for (int k = 0; k <= cnt_ / 16; k++) { const auto z = std::polar(1.0, w * 16 * k); float* p = s_.data() + g * 16 * (size_t)(cnt_ / 16 + 1) + k * 16 + l; p[0] = (float)z.real(); p[8] = (float)z.imag(); }
        }
        ar_.assign((size_t)Mc_ * 8, 0.f); ai_ = ar_; br_ = ar_; bi_ = ar_;
        yr_.resize((size_t)G_); yi_ = yr_; cr_ = yr_; ci_ = yr_;
        for (size_t i = 0; i < ps.size(); i++) {
            Look* k = nullptr;
            for (Look& x : looks_) if (x.sf == ps[i].sf) k = &x;
            if (!k) {
                Look x;
                x.sf = ps[i].sf; x.N = 1 << x.sf; x.pre = ps[i].preamble;
                x.step = (int64_t)(x.pre - 2) * x.N;           // a preamble from any chip on holds one window of two symbols
                x.next = 2 * x.N;
                for (int c = 0; c < x.N; c++) { const double ph = 2 * kPi * ((double)c * c / (2.0 * x.N) - 0.5 * c); x.re.push_back((float)std::cos(ph)); x.im.push_back((float)-std::sin(ph)); }
                x.tw = factors(2 * x.N);
                looks_.push_back(std::move(x)); k = &looks_.back();
            }
            k->params.push_back((int)i);
            keepChips_ = std::max(keepChips_, (int64_t)(ps[i].preamble + 8) << ps[i].sf);
        }
        int nMax = 0;
        for (const Look& k : looks_) nMax = std::max(nMax, k.N);
        wr_.assign((size_t)nMax * 16, 0.f); wi_ = wr_; vr_ = wr_; vi_ = wr_;
        free_.resize(ps.size());
        lastEnd_.assign(offsets.size() * 2 * ps.size(), 0);
        in_.assign((size_t)O_ / 2, cf32(0, 0));
    }

    void feed(const cf32* x, size_t n) { if (n > 0) open_ = true; put(x, n); }

    // the end of a recording: silence until a packet that ends with the last sample has gone through
    void flush() {
        if (!open_) return;
        open_ = false;
        int nMax = 0;
        for (const Look& k : looks_) nMax = std::max(nMax, k.N);
        const std::vector<cf32> z((size_t)(M_ + (int)(D_ * (rho_ * 4 * nMax + 128))), cf32(0, 0));
        put(z.data(), z.size());
    }

private:
    struct Look { int sf = 0, N = 0, pre = 0; int64_t step = 0, next = 0; std::vector<float> re, im, tw; std::vector<int> params; };
    struct Run {                              // a demodulator at work on one channel and polarity
        std::unique_ptr<lora::Demod> dm; std::shared_ptr<lora::ChipStream> cs; lora::ChanBuf buf;
        int channel = 0, pol = 0, param = 0;
        int64_t until = 0, have = 0; uint64_t seen = 0;
    };
    double fs_, out_ = 0, rho_ = 0;
    std::vector<double> offsets_;
    std::vector<lora::Params> ps_;
    int D_ = 1, M_ = 0, O_ = 2, H_ = 0, Mc_ = 0, cnt_ = 0, G_ = 0, lm_ = 0, edge_ = 0;
    int64_t block_ = 0, keepChips_ = 0;
    bool open_ = false;
    std::vector<cf32> in_;                    // from input sample block_ x H_ - O_ / 2 on
    std::vector<float> xr_, xi_, twC_, h_, s_, t_, ar_, ai_, br_, bi_, wr_, wi_, vr_, vi_, lr_, li_;
    std::vector<int> bin_;
    std::vector<int64_t> kc_, lastEnd_;       // lastEnd_: where the last frame ended (channel sample)
    std::vector<double> fr_;
    std::vector<std::vector<float>> yr_, yi_, cr_, ci_;   // per eight channels: the channel samples from yBase_ on, the chips from cBase_ on
    int64_t yBase_ = 0, cBase_ = 0;
    std::vector<Look> looks_;
    std::vector<std::unique_ptr<Run>> runs_;
    std::vector<std::vector<std::unique_ptr<Run>>> free_;
    std::vector<cf32> tmp_;
    std::vector<std::complex<float>> line_;
    std::vector<lora::RxFrame> frames_;

    static std::vector<float> factors(int n) {
        std::vector<float> w;
        for (; n >= 4; n /= 4)
            for (int p = 0; p < n / 4; p++)
                for (int e = 1; e <= 3; e++) { const double a = -2 * dect2::math::kPi * p * e / n; w.push_back((float)std::cos(a)); w.push_back((float)std::sin(a)); }
        return w;
    }

    void put(const cf32* x, size_t n) {
        while (n > 0) {
            const size_t m = std::min(n, (size_t)M_ - in_.size()), o = in_.size();
            in_.resize(o + m);
            for (size_t i = 0; i < m; i++) {      // what is not a number counts as zero (and what would not stay finite)
                const float a = x[i].real(), b = x[i].imag();
                in_[o + i] = cf32(std::fabs(a) <= 1e12f ? a : 0.f, std::fabs(b) <= 1e12f ? b : 0.f);
            }
            x += m; n -= m;
            if (in_.size() == (size_t)M_) { segment(); in_.erase(in_.begin(), in_.begin() + H_); }
        }
    }

    void segment() {
        using dect2::math::kPi;
        for (int j = 0; j < M_; j++) { xr_[(size_t)j] = in_[(size_t)j].real(); xi_[(size_t)j] = in_[(size_t)j].imag(); }
        fftSplit(xr_.data(), xi_.data(), lm_, false);
        const int64_t start = block_ * (int64_t)H_ - O_ / 2, made = block_ * (int64_t)cnt_;
        const size_t skip = (size_t)(O_ / 2 / D_);
        for (int g = 0; g < G_; g++) {
            const float* h = h_.data() + (size_t)g * (size_t)Mc_ * 8; const int* b = bin_.data() + (size_t)g * (size_t)Mc_ * 8;
            const auto take = [&](int from, int to) { for (int k = from * 8; k < to * 8; k++) { ar_[(size_t)k] = xr_[(size_t)b[k]] * h[k]; ai_[(size_t)k] = xi_[(size_t)b[k]] * h[k]; } };
            take(0, edge_);
            std::fill(ar_.begin() + edge_ * 8, ar_.begin() + (Mc_ - edge_) * 8, 0.f); std::fill(ai_.begin() + edge_ * 8, ai_.begin() + (Mc_ - edge_) * 8, 0.f);
            take(Mc_ - edge_, Mc_);
            const bool other = fft8(ai_.data(), ar_.data(), bi_.data(), br_.data(), twC_.data(), Mc_);   // real and imaginary part swapped: the inverse
            float p[16] = {};
            for (int l = 0; l < 8 && (size_t)(g * 8 + l) < offsets_.size(); l++) {
                const size_t c = (size_t)(g * 8 + l);
                // the shift by whole bins starts anew at every segment; the rest runs on the output's number
                const int64_t sm = (start % M_ + M_) % M_, km = (kc_[c] % M_ + M_) % M_;
                const auto z = std::polar(1.0, -2 * kPi * (std::fmod(fr_[c] / out_ * (double)made, 1.0) + (double)((km * sm) % M_) / M_));
                p[l] = (float)z.real(); p[8 + l] = (float)z.imag();
            }
            auto& yr = yr_[(size_t)g]; auto& yi = yi_[(size_t)g];
            const size_t o = yr.size();
            yr.resize(o + (size_t)cnt_ * 8); yi.resize(o + (size_t)cnt_ * 8);
            turn8((other ? br_ : ar_).data() + skip * 8, (other ? bi_ : ai_).data() + skip * 8, p, s_.data() + (size_t)g * 16 * (size_t)(cnt_ / 16 + 1), t_.data() + g * 256, cnt_, yr.data() + o, yi.data() + o);
        }
        block_++;
        chips();
        for (Look& k : looks_)
            while (k.next + 4 * k.N <= cEnd()) { look(k); k.next += k.step; }
        const int64_t end = block_ * (int64_t)cnt_;
        for (size_t i = 0; i < runs_.size();) {
            Run& r = *runs_[i];
            step(r, end);
            if (!r.dm->busy() && end >= r.until) { free_[(size_t)r.param].push_back(std::move(runs_[i])); runs_.erase(runs_.begin() + (ptrdiff_t)i); }
            else i++;
        }
        // forget what no later start reads
        const int64_t keepC = cEnd() - keepChips_, keepY = (int64_t)((double)keepC * rho_) - 128;
        if (keepC - cBase_ > keepChips_) { for (int g = 0; g < G_; g++) { drop(cr_[(size_t)g], keepC - cBase_); drop(ci_[(size_t)g], keepC - cBase_); } cBase_ = keepC; }
        if (keepY - yBase_ > keepChips_) { for (int g = 0; g < G_; g++) { drop(yr_[(size_t)g], keepY - yBase_); drop(yi_[(size_t)g], keepY - yBase_); } yBase_ = keepY; }
    }
    static void drop(std::vector<float>& v, int64_t n) { v.erase(v.begin(), v.begin() + (ptrdiff_t)(n * 8)); }
    int64_t cEnd() const { return cBase_ + (int64_t)(cr_[0].size() / 8); }

    // the channels at the chip rate: chip m lies at channel sample m x rho
    void chips() {
        const int64_t end = block_ * (int64_t)cnt_, m0 = cEnd(), m1 = (int64_t)std::floor((double)(end - 4) / rho_);
        if (m1 < m0) return;
        for (int g = 0; g < G_; g++) {
            auto& cr = cr_[(size_t)g]; auto& ci = ci_[(size_t)g];
            const size_t o = cr.size();
            cr.resize(o + (size_t)(m1 - m0 + 1) * 8); ci.resize(cr.size());
            between8(yr_[(size_t)g].data(), yi_[(size_t)g].data(), m0, (int)(m1 - m0 + 1), rho_, yBase_, cr.data() + o, ci.data() + o);
        }
    }

    // The line of a window over its mean, and with its continuation in a neighbouring window, that start a demodulator. Noise passes the first in a few
    // of a hundred windows, both in one of several thousand. A window at SF6 is only 128 chips long: its weakest preambles need the lower limits.
    static float line(const Look& k) { return k.sf == 6 ? 7.f : 9.f; }
    static float more(const Look& k) { return k.sf == 6 ? 16.f : 17.f; }

    void look(Look& k) {
        const int n = 2 * k.N;
        for (int pol = 0; pol < 2; pol++)
            for (int g = 0; g < G_; g++) {
                const size_t at = (size_t)(k.next - cBase_) * 8;
                dechirp8(cr_[(size_t)g].data() + at, ci_[(size_t)g].data() + at, k.re.data(), k.im.data(), pol ? -1.f : 1.f, n, k.N - 1, wr_.data(), wi_.data());
                const bool o = fft8(wr_.data(), wi_.data(), vr_.data(), vi_.data(), k.tw.data(), n);
                float q[8];
                peak8((o ? vr_ : wr_).data(), (o ? vi_ : wi_).data(), n, q);
                for (int l = 0; l < 8 && (size_t)(g * 8 + l) < offsets_.size(); l++)
                    if (q[l] > line(k) && goesOn(k, g, l, pol, q[l])) begin(k, g * 8 + l, pol);
            }
    }

    // the spectrum of one channel's window from chip `from` on, over its mean
    void one(const Look& k, int g, int l, int pol, int64_t from, std::vector<std::complex<float>>& y) {
        const int n = 2 * k.N;
        std::vector<float>& re = lr_; std::vector<float>& im = li_;
        re.resize((size_t)n); im.resize((size_t)n);
        const float* a = cr_[(size_t)g].data() + (from - cBase_) * 8 + l; const float* b = ci_[(size_t)g].data() + (from - cBase_) * 8 + l;
        double e = 0;
        for (int c = 0; c < n; c++) {
            const float x = a[c * 8], z = b[c * 8], r = k.re[(size_t)(c & (k.N - 1))], i = pol ? -k.im[(size_t)(c & (k.N - 1))] : k.im[(size_t)(c & (k.N - 1))];
            re[(size_t)c] = x * r - z * i; im[(size_t)c] = x * i + z * r;
            e += (double)x * x + (double)z * z;
        }
        fftSplit(re.data(), im.data(), k.sf + 1, false);
        const float s = e > 0 ? (float)(1 / std::sqrt(e)) : 0.f;
        y.resize((size_t)n);
        for (int c = 0; c < n; c++) y[(size_t)c] = {re[(size_t)c] * s, im[(size_t)c] * s};
    }
    bool goesOn(const Look& k, int g, int l, int pol, float q) {
        const int n = 2 * k.N;
        std::vector<std::complex<float>>& y = line_;
        // twice the bin, odd: half way to the next one
        auto power = [&](int h) { h = (h % (2 * n) + 2 * n) % (2 * n); const auto a = y[(size_t)(h / 2)]; return h % 2 ? 0.5f * std::norm(a - y[(size_t)((h / 2 + 1) % n)]) : std::norm(a); };
        one(k, g, l, pol, k.next, y);
        int best = 0; float top = 0;
        for (int h = 0; h < 2 * n; h++) if (const float v = power(h); v > top) { top = v; best = h; }
        for (const int64_t from : {k.next - n, k.next + n}) {
            if (from < cBase_) continue;
            one(k, g, l, pol, from, y);
            for (int d = -2; d <= 2; d++) if (q + power(best + d) > more(k)) return true;
        }
        return false;
    }

    void begin(const Look& k, int channel, int pol) {
        const int64_t end = block_ * (int64_t)cnt_, until = (int64_t)((double)(k.next + 6 * k.N) * rho_) + 128;
        for (const int i : k.params) {
            Run* r = nullptr;
            for (auto& x : runs_) if (x->channel == channel && x->pol == pol && x->param == i) r = x.get();
            if (r) { r->until = std::max(r->until, until); continue; }
            starts++;
            auto& fr = free_[(size_t)i];
            std::unique_ptr<Run> n;
            if (!fr.empty()) { n = std::move(fr.back()); fr.pop_back(); }
            else { n = std::make_unique<Run>(); n->cs = std::make_shared<lora::ChipStream>(rho_); n->dm = std::make_unique<lora::Demod>(ps_[(size_t)i], out_, 1, n->cs); }
            n->channel = channel; n->pol = pol; n->param = i; n->until = until; n->seen = 0;
            const int64_t from = std::max<int64_t>({(int64_t)((double)(k.next - (int64_t)(k.pre + 1) * k.N) * rho_), lastEnd_[last(channel, pol, i)], 0});
            n->have = std::min(end, std::max<int64_t>(from - 96, yBase_));
            n->buf.clear(n->have);
            *n->cs = lora::ChipStream(rho_);
            n->dm->reset(std::max(from, n->have + 2));
            runs_.push_back(std::move(n));
        }
    }
    size_t last(int channel, int pol, int param) const { return ((size_t)channel * 2 + (size_t)pol) * ps_.size() + (size_t)param; }

    void step(Run& r, int64_t end) {
        const float* a = yr_[(size_t)(r.channel / 8)].data() + (r.have - yBase_) * 8 + r.channel % 8;
        const float* b = yi_[(size_t)(r.channel / 8)].data() + (r.have - yBase_) * 8 + r.channel % 8;
        tmp_.resize((size_t)(end - r.have));
        const float sg = r.pol ? -1.f : 1.f;
        for (size_t i = 0; i < tmp_.size(); i++) tmp_[i] = cf32(a[i * 8], sg * b[i * 8]);
        r.buf.append(tmp_.data(), tmp_.size());
        r.have = end;
        r.cs->extend(r.buf);
        frames_.clear();
        r.dm->process(r.buf, frames_);
        preambles += r.dm->stats().preambles - r.seen; r.seen = r.dm->stats().preambles;
        for (lora::RxFrame& f : frames_) {
            lastEnd_[last(r.channel, r.pol, r.param)] = (int64_t)f.endSample;
            found.push_back({r.channel, f.endSample / out_, std::move(f)});
        }
        const int64_t keep = std::min(r.buf.end(), r.dm->oldestNeeded());
        r.buf.trim(keep); r.cs->trimToSample(keep);
    }
};

} // namespace dect2::rclink
