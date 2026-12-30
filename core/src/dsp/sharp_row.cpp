// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/sharp_row.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/spectrum.h"
#include "dect2/dsp/zoom_spectrum.h"
#include <cmath>

namespace dect2::sharp {

void ShortSide::setup(size_t n, double hop, double fs, uint64_t pos) {
    stop();
    if (!(fs > 0) || (double)n / fs < 1.25 / 30) return;   // the window fits in a row: its bursts are a row long already
    size_t k = 32;
    if (hop / 4 < (double)k) return;
    while ((double)k * 2 <= hop / 4 && k < kMaxShort) k *= 2;   // 4 to 8 ms at the low rates
    if (k * 4 > n) return;
    n_ = n; nS_ = k;
    log2_ = (int)std::lround(std::log2((double)k));
    delay_ = (uint64_t)std::llround(((double)n - hop) / 2);
    flat_ = fs > 4e6;
    step_ = flat_ ? k : k / 2;   // Hann, half overlapped: a pulse anywhere counts with at least two thirds of its power
    next_ = pos;
    win_.resize(k); specwin::make(flat_ ? specwin::Rect : specwin::Hann, win_.data(), (int)k);
    re_.assign(k, 0.f); im_.assign(k, 0.f); acc_.assign(k, 0.f);
}

void ShortSide::run(const cf32* ring, uint64_t pos) {
    const size_t k = nS_, mask = n_ - 1;
    while (next_ + k + delay_ <= pos) {
        const size_t at = (size_t)next_ & mask, a = std::min(k, n_ - at);
        const float* w = win_.data(); float* re = re_.data(); float* im = im_.data(); float* acc = acc_.data();
        const cf32* x = ring + at;
        for (size_t i = 0; i < a; i++) { re[i] = x[i].real() * w[i]; im[i] = x[i].imag() * w[i]; }
        for (size_t i = a; i < k; i++) { re[i] = ring[i - a].real() * w[i]; im[i] = ring[i - a].imag() * w[i]; }
        fftSplit(re, im, log2_, false);
        for (size_t i = 0; i < k; i++) acc[i] += re[i] * re[i] + im[i] * im[i];
        count_++;
        next_ += step_;
    }
}

void ShortSide::flush(std::vector<float>& sum, size_t& count, bool& raise) {
    raise = !flat_;
    if (sum.size() != nS_) { sum.assign(nS_, 0.f); count = 0; }
    for (size_t i = 0; i < nS_; i++) sum[i] += acc_[i];
    std::fill(acc_.begin(), acc_.end(), 0.f);
    count += count_; count_ = 0;
}

// out[i]: the highest of in[i - r .. i + r], round the ends (van Herk: three comparisons a value whatever r is)
static void dilate(const std::vector<float>& in, size_t r, std::vector<float>& out, std::vector<float>& a, std::vector<float>& b) {
    const size_t n = in.size(), w = 2 * r + 1, m = n + 2 * r;
    a.resize(m); b.resize(m); out.resize(n);
    auto at = [&](size_t i) { return in[(i + n * 2 - r) % n]; };
    for (size_t i = 0; i < m; i++) a[i] = i % w ? std::max(a[i - 1], at(i)) : at(i);
    for (size_t i = m; i-- > 0;) b[i] = i + 1 == m || (i + 1) % w == 0 ? at(i) : std::max(b[i + 1], at(i));
    for (size_t i = 0; i < n; i++) out[i] = std::max(b[i], a[i + w - 1]);
}

void merge(const float* lp, size_t n, float longInv, const float* sp, size_t nS, float shortInv, Row& out, bool raise) {
    out.clear();
    if (nS < 32 || n < nS * 4 || n % nS) return;
    const size_t m = n / nS, h = nS / 2;
    static thread_local std::vector<float> box, L, S, d2, d8, d64, a, b;
    box.resize(nS); L.resize(nS); S.resize(nS);
    for (size_t j = 0; j < nS; j++) {   // the long bins from half a short bin below to half above
        float lane[4] = {};
        auto add = [&](const float* p, size_t c) { for (size_t i = 0; i + 4 <= c; i += 4) for (int q = 0; q < 4; q++) lane[q] += p[i + q]; for (size_t i = c & ~(size_t)3; i < c; i++) lane[0] += p[i]; };
        if (j == 0) { add(lp + n - m / 2, m / 2); add(lp, m / 2); } else add(lp + j * m - m / 2, m);
        box[j] = lane[0] + lane[1] + lane[2] + lane[3];
    }
    float top = 0;
    for (size_t j = 0; j < nS; j++) {   // three short bins: the window's main lobe, so a carrier has all its power in both
        const size_t p = j ? j - 1 : nS - 1, q = j + 1 < nS ? j + 1 : 0;
        L[j] = std::max((box[p] + box[j] + box[q]) * longInv, 1e-20f);
        S[j] = std::max((sp[p] + sp[j] + sp[q]) * shortInv, 1e-20f);
        top = std::max(top, L[j]);
    }
    // the most a steady spectrum can put into S[j]: what is near, and the side lobes of the Hann window of what is further
    if (raise) { dilate(L, 2, d2, a, b); dilate(L, 8, d8, a, b); dilate(L, std::min<size_t>(64, nS / 2 - 1), d64, a, b); }
    out.dimDb.resize(nS); out.levelDb.resize(nS);
    const float perBin = 1.f / (float)(3 * m);
    for (size_t i = 0; i < nS; i++) {
        const size_t j = (i + h) % nS, p = j ? j - 1 : nS - 1, q = j + 1 < nS ? j + 1 : 0;
        const float under = -spectrumDb(std::max({S[p], S[j], S[q]}) / L[j]);
        out.dimDb[i] = under <= kDimFrom ? 0.f : under >= kDimFull ? -under : -under * (under - kDimFrom) / (kDimFull - kDimFrom);
        if (!raise) { out.levelDb[i] = kNoLevel; continue; }
        const float most = std::max({d2[j], d8[j] * 8e-4f, d64[j] * 1e-6f, top * 1e-9f});
        const float over = spectrumDb(S[j] / most);
        out.levelDb[i] = over <= kRaiseFrom ? kNoLevel
                       : spectrumDb(S[j] * perBin) - (over >= kRaiseFull ? 0.f : over * (kRaiseFull - over) / (kRaiseFull - kRaiseFrom));
    }
}

void apply(const Row& r, const float* in, size_t n, float* out, float off, bool dim) {
    const size_t nS = r.dimDb.size();
    if (nS == 0 || r.levelDb.size() != nS || n % nS) { if (in != out) std::copy(in, in + n, out); return; }
    const size_t m = n / nS;
    for (size_t j = 0; j <= nS; j++) {   // short bin j is centred on long bin j * m; the last half of a bin is the first bin round the end
        const size_t c = j * m, a = c < m / 2 ? 0 : c - m / 2, b = std::min(n, c + m / 2);
        const float g = dim ? r.dimDb[j % nS] : 0.f, lv = r.levelDb[j % nS] - off;
        for (size_t i = a; i < b; i++) out[i] = std::max(in[i] + g, lv);
    }
}

}  // namespace dect2::sharp
