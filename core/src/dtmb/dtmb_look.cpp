// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The cheap look in front of the frame search (see dtmb_look.h).
#include "dect2/dtmb/dtmb_look.h"
#include "dect2/dtmb/dtmb_defs.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::dtmb {

namespace {

typedef float Vec4 __attribute__((vector_size(16)));
inline Vec4 load4(const float* p) { Vec4 v; std::memcpy(&v, p, sizeof v); return v; }

// Splits the symbols into real and imaginary parts; a symbol whose power is over the limit (an impulse) becomes zero
DECT2_SIMD_BODY void splitLimitedBody(const float* x, int n, float limit, float* re, float* im) {
    for (int i = 0; i < n; i++) {
        const float a = x[2 * i], b = x[2 * i + 1], keep = a * a + b * b <= limit ? 1.f : 0.f;
        re[i] = a * keep; im[i] = b * keep;
    }
}
DECT2_AVX2_DISPATCH(void, splitLimited, (const float* x, int n, float limit, float* re, float* im), (x, n, limit, re, im))

// fold[m] += x[m] conj(x[m + lag])
DECT2_SIMD_BODY void addProductsBody(const float* re, const float* im, int lag, int n, float* fr, float* fi) {
    const float* re2 = re + lag; const float* im2 = im + lag;
    int m = 0;
    for (; m + 4 <= n; m += 4) {
        const Vec4 a = load4(re + m), b = load4(im + m), c = load4(re2 + m), d = load4(im2 + m);
        const Vec4 r = load4(fr + m) + a * c + b * d, i = load4(fi + m) + b * c - a * d;
        std::memcpy(fr + m, &r, sizeof r); std::memcpy(fi + m, &i, sizeof i);
    }
    for (; m < n; m++) { fr[m] += re[m] * re2[m] + im[m] * im2[m]; fi[m] += im[m] * re2[m] - re[m] * im2[m]; }
}
DECT2_AVX2_DISPATCH(void, addProducts, (const float* re, const float* im, int lag, int n, float* fr, float* fi), (re, im, lag, n, fr, fi))

DECT2_SIMD_BODY float power4Body(const float* v, int n) {
    Vec4 s = {0, 0, 0, 0};
    for (int i = 0; i + 4 <= n; i += 4) { const Vec4 a = load4(v + i); s += a * a; }
    return s[0] + s[1] + s[2] + s[3];
}
DECT2_AVX2_DISPATCH(float, power4, (const float* v, int n), (v, n))

} // namespace

float HeaderLook::measure(const std::complex<float>* x) {
    // the level of the block: the power that three tenths of its pieces exceed, which neither impulses nor a gap of zeros over half of it move much
    constexpr int kPiece = 128;
    const float* f = reinterpret_cast<const float*>(x);
    pow_.clear();
    for (int i = 0; i + kPiece <= kLook; i += kPiece) pow_.push_back(power4(f + 2 * i, 2 * kPiece) / kPiece);
    const size_t at = pow_.size() * 7 / 10;
    std::nth_element(pow_.begin(), pow_.begin() + (std::ptrdiff_t)at, pow_.end());
    const float level = pow_[at];
    if (!(level > 0.f)) return 0.f;
    re_.resize((size_t)kLook); im_.resize((size_t)kLook);
    splitLimited(f, kLook, 8.f * level, re_.data(), im_.data());

    float best = 0.f;
    for (int k = 0; k < 3; k++) {
        const HeaderInfo& hi = headerInfo((Header)k);
        const int Lf = hi.length + kBody, lag = hi.cyclic() ? hi.core : Lf, width = hi.cyclic() ? hi.length - hi.core : hi.length;
        fr_.assign((size_t)Lf, 0.f); fi_.assign((size_t)Lf, 0.f);
        for (int s = 0; s + Lf + lag <= kLook; s += Lf) addProducts(&re_[(size_t)s], &im_[(size_t)s], lag, Lf, fr_.data(), fi_.data());
        // sums over the length of the repeat, the frame taken as a ring; every 16th place will do
        cr_.resize((size_t)(Lf + width + 1)); ci_.resize(cr_.size());
        cr_[0] = ci_[0] = 0;
        for (int m = 0; m < Lf + width; m++) {
            const size_t j = (size_t)(m < Lf ? m : m - Lf);
            cr_[(size_t)m + 1] = cr_[(size_t)m] + fr_[j]; ci_[(size_t)m + 1] = ci_[(size_t)m] + fi_[j];
        }
        const double mr = cr_[(size_t)Lf] / Lf * width, mi = ci_[(size_t)Lf] / Lf * width;
        pow_.clear();
        float top = 0.f;
        for (int m = 0; m < Lf; m += 16) {
            const double a = cr_[(size_t)(m + width)] - cr_[(size_t)m] - mr, b = ci_[(size_t)(m + width)] - ci_[(size_t)m] - mi;
            const float p = (float)(a * a + b * b);
            pow_.push_back(p);
            top = std::max(top, p);
        }
        // (not the median: the sums that a header of PN595 touches fill more than a quarter of the frame)
        std::nth_element(pow_.begin(), pow_.begin() + (std::ptrdiff_t)(pow_.size() * 3 / 8), pow_.end());
        const float usual = pow_[pow_.size() * 3 / 8];
        if (usual > 0.f) best = std::max(best, top / usual);
    }
    return best;
}

} // namespace dect2::dtmb
