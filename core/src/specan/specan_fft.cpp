// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The spectrum analyser's transform (specan_fft.h): radix 4, decimation in frequency, one radix 2 stage first when n is not a power of 4.
#include "specan_fft.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace {
typedef float V4 __attribute__((vector_size(16)));

DECT2_SIMD_BODY void ld(V4& v, const float* p) { std::memcpy(&v, p, 16); }
DECT2_SIMD_BODY void st(float* p, const V4& v) { std::memcpy(p, &v, 16); }
// four windowed samples, real and imaginary parts apart
DECT2_SIMD_BODY void ldIq(V4& r, V4& i, const float* x, const float* w) {
    V4 a, b, k;
    ld(a, x); ld(b, x + 4); ld(k, w);
    r = __builtin_shufflevector(a, b, 0, 2, 4, 6) * k;
    i = __builtin_shufflevector(a, b, 1, 3, 5, 7) * k;
}
DECT2_SIMD_BODY void bfly4(V4* r, V4* i) {
    const V4 ar = r[0] + r[2], ai = i[0] + i[2], br = r[0] - r[2], bi = i[0] - i[2];
    const V4 cr = r[1] + r[3], ci = i[1] + i[3], dr = r[1] - r[3], di = i[1] - i[3];
    r[0] = ar + cr; i[0] = ai + ci;
    r[1] = br + di; i[1] = bi - dr;
    r[2] = ar - cr; i[2] = ai - ci;
    r[3] = br - di; i[3] = bi + dr;
}
DECT2_SIMD_BODY void turn(V4* r, V4* i, const float* t) {
    for (int m = 1; m < 4; m++) {
        V4 c, s;
        ld(c, t + 8 * (m - 1)); ld(s, t + 8 * (m - 1) + 4);
        const V4 a = r[m] * c - i[m] * s;
        i[m] = r[m] * s + i[m] * c;
        r[m] = a;
    }
}
DECT2_SIMD_BODY void transpose(V4* v) {
    const V4 a = __builtin_shufflevector(v[0], v[1], 0, 4, 1, 5), b = __builtin_shufflevector(v[0], v[1], 2, 6, 3, 7);
    const V4 c = __builtin_shufflevector(v[2], v[3], 0, 4, 1, 5), d = __builtin_shufflevector(v[2], v[3], 2, 6, 3, 7);
    v[0] = __builtin_shufflevector(a, c, 0, 1, 4, 5); v[1] = __builtin_shufflevector(a, c, 2, 3, 6, 7);
    v[2] = __builtin_shufflevector(b, d, 0, 1, 4, 5); v[3] = __builtin_shufflevector(b, d, 2, 3, 6, 7);
}

DECT2_SIMD_BODY void stage(float* __restrict re, float* __restrict im, int len, const float* __restrict t) {
    const int q = len / 4;
    for (int j = 0; j < q; j += 4, t += 24) {
        V4 r[4], i[4];
        for (int m = 0; m < 4; m++) { ld(r[m], re + j + m * q); ld(i[m], im + j + m * q); }
        bfly4(r, i);
        turn(r, i, t);
        for (int m = 0; m < 4; m++) { st(re + j + m * q, r[m]); st(im + j + m * q, i[m]); }
    }
}

// the last two stages of 16 samples and the power
DECT2_SIMD_BODY void last16(const float* re, const float* im, const float* t, float* pow, bool first) {
    V4 r[4], i[4];
    for (int m = 0; m < 4; m++) { ld(r[m], re + 4 * m); ld(i[m], im + 4 * m); }
    bfly4(r, i);
    turn(r, i, t);
    transpose(r); transpose(i);
    bfly4(r, i);
    for (int m = 0; m < 4; m++) {
        V4 p = r[m] * r[m] + i[m] * i[m];
        if (!first) { V4 o; ld(o, pow + 4 * m); p += o; }
        st(pow + 4 * m, p);
    }
}

DECT2_SIMD_BODY void powerBody(const float* x, const float* w, int n, const SaPowerFft::Stage* s, int ns, const float* tw, float* __restrict re,
                               float* __restrict im, float* __restrict pow, bool first) {
    int k = 0;
    if (s[0].len == n) {
        const int q = n / 4;
        const float* t = tw + s[0].tw;
        for (int j = 0; j < q; j += 4, t += 24) {
            V4 r[4], i[4];
            for (int m = 0; m < 4; m++) ldIq(r[m], i[m], x + 2 * (j + m * q), w + j + m * q);
            bfly4(r, i);
            turn(r, i, t);
            for (int m = 0; m < 4; m++) { st(re + j + m * q, r[m]); st(im + j + m * q, i[m]); }
        }
        k = 1;
    } else {   // two halves; the factors of this stage stand at the start of tw
        const int h = n / 2;
        for (int j = 0; j < h; j += 4) {
            V4 ar, ai, br, bi, c, d;
            ldIq(ar, ai, x + 2 * j, w + j);
            ldIq(br, bi, x + 2 * (j + h), w + j + h);
            ld(c, tw + 2 * j); ld(d, tw + 2 * j + 4);
            const V4 er = ar - br, ei = ai - bi;
            st(re + j, ar + br); st(im + j, ai + bi);
            st(re + j + h, er * c - ei * d); st(im + j + h, er * d + ei * c);
        }
    }
    for (; k < ns && s[k].len > 1024; k++)
        for (int b = 0; b < n; b += s[k].len) stage(re + b, im + b, s[k].len, tw + s[k].tw);
    // the rest one piece after another, each small enough to stay in the first cache
    const int piece = s[k].len;
    for (int p = 0; p < n; p += piece) {
        for (int m = k; m + 1 < ns; m++)
            for (int b = p; b < p + piece; b += s[m].len) stage(re + b, im + b, s[m].len, tw + s[m].tw);
        const float* t = tw + s[ns - 1].tw;
        if (first) for (int b = p; b < p + piece; b += 16) last16(re + b, im + b, t, pow + b, true);
        else for (int b = p; b < p + piece; b += 16) last16(re + b, im + b, t, pow + b, false);
    }
}
DECT2_AVX2_DISPATCH(void, power, (const float* x, const float* w, int n, const SaPowerFft::Stage* s, int ns, const float* tw, float* re, float* im, float* pow, bool first),
                    (x, w, n, s, ns, tw, re, im, pow, first))
} // namespace

SaPowerFft::SaPowerFft(int n, int frames) : n_(n) {
    win_.assign((size_t)n, 0.f); re_.assign((size_t)n, 0.f); im_.assign((size_t)n, 0.f);
    double sum = 0;
    for (int i = 0; i < n; i++) { win_.data()[i] = 0.5f - 0.5f * std::cos(2 * M_PI * (i + 0.5) / n); sum += win_.data()[i]; }
    const float k = (float)(1 / (sum * std::sqrt((double)frames)));
    for (int i = 0; i < n; i++) win_.data()[i] *= k;
    int lg = 0;
    while ((1 << lg) < n) lg++;
    const bool odd = lg & 1;
    size_t at = odd ? (size_t)n : 0;
    for (int len = odd ? n / 2 : n; len >= 16; len /= 4) { stages_.push_back({len, at}); at += 6 * (size_t)len / 4; }
    tw_.assign(at, 0.f);
    float* t = tw_.data();
    if (odd) for (int j = 0; j < n / 2; j++) {
        const double a = -2 * M_PI * j / n;
        t[j / 4 * 8 + j % 4] = (float)std::cos(a); t[j / 4 * 8 + j % 4 + 4] = (float)std::sin(a);
    }
    for (const Stage& s : stages_)
        for (int j = 0; j < s.len / 4; j++)
            for (int m = 1; m < 4; m++) {
                const double a = -2 * M_PI * j * m / s.len;
                float* o = t + s.tw + (size_t)(j / 4 * 24 + (m - 1) * 8 + j % 4);
                o[0] = (float)std::cos(a); o[4] = (float)std::sin(a);
            }
    // the frequency that ends up at each place: a block's quarter m holds every fourth of its frequencies from the m-th on
    std::vector<uint32_t> f(1, 0u);
    int step = 1, len = n;
    const auto split = [&](int by) {
        std::vector<uint32_t> g;
        for (uint32_t v : f) for (int m = 0; m < by; m++) g.push_back(v + (uint32_t)(m * step));
        f.swap(g);
        step *= by; len /= by;
    };
    if (odd) split(2);
    while (len > 16) split(4);
    order_.resize((size_t)n);
    for (size_t b = 0; b < f.size(); b++)
        for (int i = 0; i < 16; i++) order_[(f[b] + (size_t)(i * step) + (size_t)n / 2) % (size_t)n] = (uint32_t)(b * 16 + (size_t)i);
}

void SaPowerFft::add(const cf32* x, float* pow, bool first) {
    power(reinterpret_cast<const float*>(x), win_.data(), n_, stages_.data(), (int)stages_.size(), tw_.data(), re_.data(), im_.data(), pow, first);
}

} // namespace dect2
