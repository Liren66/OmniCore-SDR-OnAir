// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow (802.11ah) preamble search (halow_search.h): a critically sampled filter bank of 0.5 MHz bins (2 us hops, so the 8 us period of the short training
// field is 4 hops), per bin the correlation at that lag over 64 us, and per channel the mean over its bins (each bin
// normalised by itself: a carrier or a strong neighbour in one bin does not hide the training field in the others, nor does its noise count for more).
//
// A channel answers when its correlation passes the threshold and differs as much from that of one window earlier: a steady carrier has the first but not the
// second. The thresholds lie well below what the exact detector of the chain needs (0.3 over 4 MHz).
#include "dect2/halow/halow_search.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/window.h"
#include "dect2/dsp/simd.h"
#include "dect2/halow/halow_phy.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace dect2::halow {

namespace {
constexpr double kBinHz = 0.5e6;
constexpr double kMaxGrid = 20e6;
constexpr int kTaps = 4;                 // of the prototype filter, in hops
constexpr int kLagHops = 4;              // 8 us
constexpr int kWin = 32;                // window of the correlation, 64 us
constexpr int kRun = 4;                  // hops in a row that have to answer (a training field does for some 30, noise for one or two)
constexpr int kBlock = 128;              // hops worked on at once
constexpr int kInRow = kTaps + kBlock + 8;            // a row of the input matrix: history, a block, room for whole vectors
constexpr int kHist = 72;                             // hops of history in the rows of a bin or a channel (a multiple of 8, for the window before the last one and for the doubling)
constexpr int kRow = kHist + kBlock + 8;

using cd = std::complex<double>;

// v[j] = sum over t of (-1)^t h[t] x[j + t], for the hops of one input phase
DECT2_SIMD_BODY void foldRow(const float* x, const float* h, int n, float* out) {
    const Vec8f h0 = h[0] - Vec8f{}, h1 = h[1] - Vec8f{}, h2 = h[2] - Vec8f{}, h3 = h[3] - Vec8f{};
    for (int j = 0; j < n; j += 8) {
        Vec8f a, b, c, d;
        DECT2_VEC_LOAD(a, x + j); DECT2_VEC_LOAD(b, x + j + 1); DECT2_VEC_LOAD(c, x + j + 2); DECT2_VEC_LOAD(d, x + j + 3);
        const Vec8f r = h0 * a - h1 * b + h2 * c - h3 * d;
        DECT2_VEC_STORE(out + j, r);
    }
}

// The filter bank for n hops: in: M x 2 rows of kInRow, out: M x 2 rows of kRow (written from kHist on), work: M x 2 + 8 x 2 rows of kBlock + 8
DECT2_SIMD_BODY void bankBody(const float* in, const float* h, const float* pre, const float* tw, int M, int n, float* work, float* out) {
    constexpr int R = kBlock + 8;
    const int q = M / 4;
    for (int i = 0; i < M; i++) {
        float* ur = work + 2 * i * R; float* ui = ur + R;
        foldRow(in + 2 * i * kInRow, h + kTaps * i, n, ur);
        foldRow(in + (2 * i + 1) * kInRow, h + kTaps * i, n, ui);
        const Vec8f c = pre[2 * i] - Vec8f{}, s = pre[2 * i + 1] - Vec8f{};
        for (int j = 0; j < n; j += 8) {
            Vec8f a, b;
            DECT2_VEC_LOAD(a, ur + j); DECT2_VEC_LOAD(b, ui + j);
            const Vec8f x = a * c - b * s, y = a * s + b * c;
            DECT2_VEC_STORE(ur + j, x); DECT2_VEC_STORE(ui + j, y);
        }
    }
    for (int a = 0; a < q; a++) {   // DFT of 4 over the rows a, a + q, a + 2q, a + 3q, in place
        float* p[8];
        for (int b = 0; b < 4; b++) { p[2 * b] = work + 2 * (a + b * q) * R; p[2 * b + 1] = p[2 * b] + R; }
        for (int j = 0; j < n; j += 8) {
            Vec8f v[8];
            for (int k = 0; k < 8; k++) DECT2_VEC_LOAD(v[k], p[k] + j);
            const Vec8f sr = v[0] + v[4], si = v[1] + v[5], dr = v[0] - v[4], di = v[1] - v[5];
            const Vec8f tr = v[2] + v[6], ti = v[3] + v[7], er = v[2] - v[6], ei = v[3] - v[7];
            v[0] = sr + tr; v[1] = si + ti; v[2] = dr + ei; v[3] = di - er;
            v[4] = sr - tr; v[5] = si - ti; v[6] = dr - ei; v[7] = di + er;
            for (int k = 0; k < 8; k++) DECT2_VEC_STORE(p[k] + j, v[k]);
        }
    }
    for (int k = 0; k < M; k++) {
        float* yr = out + 2 * k * kRow + kHist; float* yi = yr + kRow;
        const float* w = tw + 2 * k * q;
        const float* base = work + 2 * (k & 3) * q * R;
        for (int j = 0; j < n; j += 8) {
            Vec8f sr{}, si{};
            for (int a = 0; a < q; a++) {
                Vec8f vr, vi;
                DECT2_VEC_LOAD(vr, base + 2 * a * R + j); DECT2_VEC_LOAD(vi, base + (2 * a + 1) * R + j);
                const Vec8f c = w[2 * a] - Vec8f{}, s = w[2 * a + 1] - Vec8f{};
                sr += vr * c - vi * s; si += vr * s + vi * c;
            }
            DECT2_VEC_STORE(yr + j, sr); DECT2_VEC_STORE(yi + j, si);
        }
    }
}
DECT2_AVX2_DISPATCH(void, bank, (const float* in, const float* h, const float* pre, const float* tw, int M, int n, float* work, float* out), (in, h, pre, tw, M, n, work, out))

// Window sum over 32 hops of a row, by doubling (no running sum: nothing drifts and nothing of a strong frame is left behind). s: two work rows
DECT2_SIMD_BODY void windowRow(const float* x, int n, float* out, float* s) {
    const float* src = x;
    int step = 1, from = kHist - 40;
    for (int l = 0; l < 5; l++) {   // each level from as far back as the next one needs
        float* o = l == 4 ? out : s + (l & 1) * kRow;
        for (int j = from; j < kHist + n; j += 8) {
            Vec8f u, v;
            DECT2_VEC_LOAD(u, src + j); DECT2_VEC_LOAD(v, src + j - step);
            const Vec8f r = u + v;
            DECT2_VEC_STORE(o + j, r);
        }
        src = o; step *= 2; from += l == 3 ? 16 : 8;
    }
}

// One bin: x its two rows; rows: {re, im, power} per hop and {re, im, power} over the window, each kRow; norm: for n hops the correlation {re, im} and its
// change against the window before {re, im}, normalised to the power there is without what was there before
DECT2_SIMD_BODY void binBody(const float* x, int n, float* rows, float* norm, float* s) {
    constexpr int R = kBlock + 8;
    const float* xr = x + kHist; const float* xi = xr + kRow;
    float* p = rows + kHist;
    for (int j = 0; j < n; j += 8) {
        Vec8f a, b, c, d;
        DECT2_VEC_LOAD(a, xr + j); DECT2_VEC_LOAD(b, xi + j); DECT2_VEC_LOAD(c, xr + j - kLagHops); DECT2_VEC_LOAD(d, xi + j - kLagHops);
        const Vec8f re = a * c + b * d, im = b * c - a * d, pw = a * a + b * b;
        DECT2_VEC_STORE(p + j, re); DECT2_VEC_STORE(p + kRow + j, im); DECT2_VEC_STORE(p + 2 * kRow + j, pw);
    }
    for (int q = 0; q < 3; q++) windowRow(rows + q * kRow, n, rows + (3 + q) * kRow, s);
    const float *cr = rows + 3 * kRow + kHist, *ci = cr + kRow, *e = ci + kRow;
    for (int j = 0; j < n; j++) {
        const float pp = e[j] * e[j - kLagHops] + 1e-37f, pr = cr[j - kWin - kLagHops], pi = ci[j - kWin - kLagHops];
        // the power without what repeated before, or without what repeats now when that is more: a strong carrier's power wavers by more than all the rest, which
        // its own correlation follows; and not less than the rounding of the subtraction
        const float was = pr * pr + pi * pi, now = cr[j] * cr[j] + ci[j] * ci[j], rest = pp - (was < now ? was : now), least = 1e-6f * pp;
        const float a = 1.f / std::sqrt(pp), b = 1.f / std::sqrt(rest > least ? rest : least);
        norm[j] = cr[j] * a; norm[R + j] = ci[j] * a;
        norm[2 * R + j] = (cr[j] - pr) * b; norm[3 * R + j] = (ci[j] - pi) * b;
    }
}
DECT2_AVX2_DISPATCH(void, bin, (const float* x, int n, float* rows, float* norm, float* s), (x, n, rows, norm, s))

// One channel, the mean of its bins: ans[j] is 1 where hop j answers. Returns whether any does.
DECT2_SIMD_BODY bool channelBody(const float* norm, int bins, float thr, float change, int n, float* ans) {
    constexpr int R = kBlock + 8;
    const float t2 = thr * thr * (float)(bins * bins), u2 = change * change * (float)(bins * bins);
    float any = 0.f;
    float sum[4][R];
    for (int q = 0; q < 4; q++)
        for (int j = 0; j < n; j += 8) {
            Vec8f a{};
            for (int k = 0; k < bins; k++) { Vec8f v; DECT2_VEC_LOAD(v, norm + (4 * k + q) * R + j); a += v; }
            DECT2_VEC_STORE(sum[q] + j, a);
        }
    for (int j = 0; j < n; j++) {
        const float c2 = sum[0][j] * sum[0][j] + sum[1][j] * sum[1][j], d2 = sum[2][j] * sum[2][j] + sum[3][j] * sum[3][j];
        ans[j] = ((int)(c2 > t2) & (int)(d2 > u2)) != 0 ? 1.f : 0.f;
    }
    for (int j = 0; j < n; j++) any = ans[j] > any ? ans[j] : any;
    return any > 0.f;
}
DECT2_AVX2_DISPATCH(bool, channel, (const float* norm, int bins, float thr, float change, int n, float* ans), (norm, bins, thr, change, n, ans))

// out = x * base * tab[i], n <= Turner::kTurn
DECT2_SIMD_BODY void turnBlockBody(const cf32* x, size_t n, const float* tab, float br, float bi, cf32* out) {
    const float* in = reinterpret_cast<const float*>(x);
    float* o = reinterpret_cast<float*>(out);
    for (size_t i = 0; i < n; i++) {
        const float c = tab[2 * i] * br - tab[2 * i + 1] * bi, s = tab[2 * i] * bi + tab[2 * i + 1] * br;
        const float re = in[2 * i], im = in[2 * i + 1];
        o[2 * i] = re * c - im * s; o[2 * i + 1] = re * s + im * c;
    }
}
DECT2_AVX2_DISPATCH(void, turnBlock, (const cf32* x, size_t n, const float* tab, float br, float bi, cf32* out), (x, n, tab, br, bi, out))

constexpr float kMaxSample = 1e6f;
DECT2_SIMD_BODY float cleanBody(const cf32* x, size_t n, cf32* out) {
    const float* in = reinterpret_cast<const float*>(x);
    float* o = reinterpret_cast<float*>(out);
    Vec8f sum{};
    size_t i = 0;
    for (; i + 8 <= 2 * n; i += 8) {
        float t[8];
        for (int k = 0; k < 4; k++) {
            const float re = in[i + 2 * k], im = in[i + 2 * k + 1];
            const bool ok = ((int)(std::fabs(re) <= kMaxSample) & (int)(std::fabs(im) <= kMaxSample)) != 0;   // false for a value that is not a number
            t[2 * k] = ok ? re : 0.f; t[2 * k + 1] = ok ? im : 0.f;
        }
        Vec8f v;
        DECT2_VEC_LOAD(v, t);
        sum += v * v;
        DECT2_VEC_STORE(o + i, v);
    }
    float p = 0;
    for (int k = 0; k < 8; k++) p += sum[k];
    for (; i < 2 * n; i += 2) {
        const float re = in[i], im = in[i + 1];
        const bool ok = std::fabs(re) <= kMaxSample && std::fabs(im) <= kMaxSample;
        o[i] = ok ? re : 0.f; o[i + 1] = ok ? im : 0.f;
        p += o[i] * o[i] + o[i + 1] * o[i + 1];
    }
    return p;
}
DECT2_AVX2_DISPATCH(float, clean, (const cf32* x, size_t n, cf32* out), (x, n, out))

DECT2_SIMD_BODY float matchBody(const float* xr, const float* xi, const float* lr, const float* li, int N) {
    Vec8f sr{}, si{};
    for (int i = 0; i < N; i += 8) {
        Vec8f a, b, c, d;
        DECT2_VEC_LOAD(a, xr + i); DECT2_VEC_LOAD(b, xi + i); DECT2_VEC_LOAD(c, lr + i); DECT2_VEC_LOAD(d, li + i);
        sr += a * c + b * d; si += b * c - a * d;
    }
    float r = 0, m = 0;
    for (int k = 0; k < 8; k++) { r += sr[k]; m += si[k]; }
    return std::sqrt(r * r + m * m);
}
DECT2_AVX2_DISPATCH(float, match, (const float* xr, const float* xi, const float* lr, const float* li, int N), (xr, xi, lr, li, N))
}

float trainMatch(const float* xr, const float* xi, const float* lr, const float* li, int N) { return match(xr, xi, lr, li, N); }

double cleanCopy(const cf32* x, size_t n, cf32* out) {
    double p = 0;
    for (size_t i = 0; i < n; i += 1024) p += clean(x + i, std::min<size_t>(1024, n - i), out + i);
    return p;
}

void Turner::set(double cycles) {
    cycles_ = cycles;
    for (int i = 0; i < kTurn; i++) { const double p = -2 * math::kPi * cycles * i; tab_[2 * i] = (float)std::cos(p); tab_[2 * i + 1] = (float)std::sin(p); }
}

void Turner::run(const cf32* x, size_t n, int64_t n0, cf32* out) const {
    for (size_t i = 0; i < n;) {
        const int64_t block = (n0 + (int64_t)i) / kTurn;
        const size_t at = (size_t)(n0 + (int64_t)i - block * kTurn), m = std::min(n - i, (size_t)kTurn - at);
        const double t = cycles_ * (double)(block * kTurn), p = -2 * math::kPi * (t - std::floor(t));
        turnBlock(x + i, m, tab_ + 2 * at, (float)std::cos(p), (float)std::sin(p), out + i);
        i += m;
    }
}

void HalowSearch::configure(double inRate) {
    rate_ = inRate;
    ch_.clear();
    // the bins need a rate that is a multiple of 2 MHz; what lies further out than the 16 MHz channel is not searched
    const double g = std::min(kMaxGrid, 2e6 * std::ceil(inRate / 2e6 - 1e-9));
    gridRate_ = g;
    rs_.configure(inRate, g, 8);
    M_ = (int)std::lround(g / kBinHz);
    const int M = M_, q = M / 4;
    in_.assign((size_t)(2 * M * kInRow), 0.f);
    bin_.assign((size_t)(2 * M * kRow), 0.f);
    rows_.assign((size_t)(6 * M * kRow), 0.f);
    norm_.assign((size_t)(4 * M * (kBlock + 8)), 0.f);
    tmp_.assign((size_t)(2 * M * (kBlock + 8) + 2 * kRow), 0.f);
    hops_ = kTaps - 1; fill_ = 0; hop_ = 0;   // silence before the first sample
    // Kaiser window low pass, half a bin wide to each side, about 55 dB; stored by input phase
    h_.assign((size_t)(kTaps * M), 0.f);
    double sum = 0;
    std::vector<double> h((size_t)(kTaps * M));
    for (int i = 0; i < kTaps * M; i++) {
        const double x = i - (kTaps * M - 1) / 2.0, r = 2 * x / (kTaps * M), s = math::kPi * x / M;
        h[(size_t)i] = (std::fabs(s) < 1e-9 ? 1.0 : std::sin(s) / s) * window::besselI0(5.2 * std::sqrt(std::max(0.0, 1 - r * r)));
        sum += h[(size_t)i];
    }
    for (int i = 0; i < kTaps * M; i++) h_[(size_t)(i % M * kTaps + i / M)] = (float)(h[(size_t)i] / sum);
    // bin j is centred on (j - M / 2 + 0.5) x 0.5 MHz
    pre_.resize((size_t)(2 * M));
    for (int i = 0; i < M; i++) { const cd v = std::polar(1.0, -2 * math::kPi * i * (0.5 - M / 2) / M); pre_[(size_t)(2 * i)] = (float)v.real(); pre_[(size_t)(2 * i + 1)] = (float)v.imag(); }
    tw_.resize((size_t)(2 * M * q));
    for (int k = 0; k < M; k++) for (int a = 0; a < q; a++) {
        const cd v = std::polar(1.0, -2 * math::kPi * (a * k % M) / M);
        tw_[(size_t)(2 * (k * q + a))] = (float)v.real(); tw_[(size_t)(2 * (k * q + a) + 1)] = (float)v.imag();
    }
}

int HalowSearch::add(double hz, int w) {
    // the chain's detector needs 0.3 over its 4, 8 or 16 MHz: 0.63 over a 1 MHz channel, 0.46 over 2 MHz; wider ones need 0 dB (0.5) for the SIG field
    static const float thr[kNumWidths] = {0.42f, 0.33f, 0.30f, 0.30f, 0.30f}, change[kNumWidths] = {0.50f, 0.40f, 0.35f, 0.33f, 0.32f};
    Chan c;
    c.bins = std::min(2 * widthMhz(w), M_);   // at 2 Msps a channel of 4 MHz is wider than the grid: the part that is there
    c.lo = std::max(0, std::min(M_ - c.bins, M_ / 2 + (int)std::lround(hz / kBinHz) - c.bins / 2));
    c.thr = thr[w]; c.change = change[w];
    c.before = w == W1 ? 75 : 60;        // back to well before the start of the training field, of which 40 - 70 us are in when it is noticed
    c.after = 20;
    ch_.push_back(std::move(c));
    return (int)ch_.size() - 1;
}

// The stretch of input samples around a hop that answers
void HalowSearch::addSpan(Chan& c, int64_t hop) {
    const double per = rate_ / kBinHz;
    const int64_t from = std::max<int64_t>(0, (int64_t)((double)(hop - c.before) * per)), to = (int64_t)((double)(hop + c.after) * per);
    if (!c.found.empty() && from <= c.found.back().to) c.found.back().to = to; else c.found.push_back({from, to});
}

// n more hops through the bank and all channels
void HalowSearch::block(int n) {
    const int M = M_, R = kBlock + 8;
    bank(in_.data(), h_.data(), pre_.data(), tw_.data(), M, n, tmp_.data(), bin_.data());
    for (int k = 0; k < M; k++) {
        float* x = bin_.data() + 2 * k * kRow; float* rows = rows_.data() + 6 * k * kRow;
        bin(x, n, rows, norm_.data() + 4 * k * R, tmp_.data());
        for (int q = 0; q < 2; q++) std::memmove(x + q * kRow, x + q * kRow + n, sizeof(float) * kHist);
        for (int q = 0; q < 6; q++) std::memmove(rows + q * kRow, rows + q * kRow + n, sizeof(float) * kHist);
    }
    float ans[kBlock + 8];
    for (Chan& c : ch_) {
        if (!channel(norm_.data() + 4 * c.lo * R, c.bins, c.thr, c.change, n, ans)) { c.run = 0; continue; }
        for (int j = 0; j < n; j++) { c.run = ans[j] > 0.f ? c.run + 1 : 0; if (c.run >= kRun) addSpan(c, hop_ + j); }
    }
    for (int k = 0; k < 2 * M; k++) { float* r = in_.data() + k * kInRow; std::memmove(r, r + n, sizeof(float) * kTaps); }   // with the column being filled
    hops_ -= n;
    hop_ += n;
}

void HalowSearch::feed(const cf32* x, size_t n) {
    for (Chan& c : ch_) c.found.clear();
    if (!rs_.passthrough()) { rsOut_.clear(); rs_.process(x, n, rsOut_); x = rsOut_.data(); n = rsOut_.size(); }
    const int M = M_;
    for (size_t i = 0; i < n;) {
        // the samples of a hop go down a column of the input matrix
        const int m = (int)std::min<size_t>(n - i, (size_t)(M - fill_));
        float* p = in_.data() + (size_t)(2 * fill_ * kInRow + hops_);
        for (int k = 0; k < m; k++, p += 2 * kInRow) { p[0] = x[i + (size_t)k].real(); p[kInRow] = x[i + (size_t)k].imag(); }
        i += (size_t)m; fill_ += m;
        if (fill_ < M) break;
        fill_ = 0;
        if (++hops_ == kTaps - 1 + kBlock) block(kBlock);
    }
    if (hops_ > kTaps - 1) block(hops_ - (kTaps - 1));
}

} // namespace dect2::halow
