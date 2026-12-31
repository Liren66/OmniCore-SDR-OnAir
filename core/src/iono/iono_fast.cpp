// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/iono/iono_fast.h"
#include "dect2/iono/iono_dechirp.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <utility>

namespace dect2::iono {

namespace {

// four lanes: 8-float vectors are split badly by GCC outside AVX2
typedef float V4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));

#if defined(__clang__)
#define IONO_SHUF(a, b, i, j, k, l) __builtin_shufflevector(a, b, i, j, k, l)
#else
#define IONO_SHUF(a, b, i, j, k, l) __builtin_shuffle(a, b, I4{i, j, k, l})
#endif

DECT2_SIMD_BODY V4 load(const float* p) { V4 v; std::memcpy(&v, p, sizeof v); return v; }
DECT2_SIMD_BODY void store(float* p, V4 v) { std::memcpy(p, &v, sizeof v); }
DECT2_SIMD_BODY V4 all(float f) { return V4{f, f, f, f}; }
DECT2_SIMD_BODY float sum(V4 v) { return (v[0] + v[1]) + (v[2] + v[3]); }

DECT2_SIMD_BODY double windowSplitBody(const std::complex<float>* x, const float* win, size_t n, float* re, float* im) {
    const float* p = reinterpret_cast<const float*>(x);
    double total = 0;
    for (size_t at = 0; at < n;) {
        const size_t end = std::min(n, at + 2048);   // short float sums, added up in double
        size_t k = at;
        V4 s[4] = {all(0), all(0), all(0), all(0)};
        for (; k + 16 <= end; k += 16)
            for (int v = 0; v < 4; v++) {
                const size_t j = k + 4 * (size_t)v;
                const V4 a = load(p + 2 * j), b = load(p + 2 * j + 4), w = load(win + j);
                const V4 r = IONO_SHUF(a, b, 0, 2, 4, 6), i = IONO_SHUF(a, b, 1, 3, 5, 7);
                s[v] += r * r + i * i;
                store(re + j, r * w); store(im + j, i * w);
            }
        double part = sum((s[0] + s[1]) + (s[2] + s[3]));
        if (!(part <= 1e38)) { k = at; part = 0; }   // a sample in there is not finite: one at a time
        for (; k < end; k++) {
            std::complex<float> v = x[k];
            if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = 0;
            part += std::norm(v);
            re[k] = v.real() * win[k]; im[k] = v.imag() * win[k];
        }
        total += part;
        at = end;
    }
    return total;
}

// Transform of n points (a power of two, 16 to 256) of four lanes, natural order in and out (Stockham, radix 4, a last radix 2 pass for the odd
// powers). x and y are scratch of 2 n vectors (re, im); returns the one that holds the result.
DECT2_SIMD_BODY V4* shortForward(V4* x, V4* y, int n, const float* tw) {
    int l = n, s = 1;                        // l: length still to transform, s: transforms done side by side
    for (; l >= 4; l >>= 2, s <<= 2) {
        const int q = l / 4;
        for (int p = 0; p < q; p++, tw += 6) {
            const V4 w1r = all(tw[0]), w1i = all(tw[1]), w2r = all(tw[2]), w2i = all(tw[3]), w3r = all(tw[4]), w3i = all(tw[5]);
            for (int i = 0; i < s; i++) {
                const V4* a = x + 2 * (s * p + i);
                V4* o = y + 2 * (4 * s * p + i);
                const V4 ar = a[0], ai = a[1], br = a[2 * s * q], bi = a[2 * s * q + 1];
                const V4 cr = a[4 * s * q], ci = a[4 * s * q + 1], dr = a[6 * s * q], di = a[6 * s * q + 1];
                const V4 e0r = ar + cr, e0i = ai + ci, e1r = ar - cr, e1i = ai - ci;
                const V4 e2r = br + dr, e2i = bi + di, e3r = bi - di, e3i = dr - br;     // e3 = -j (b - d)
                o[0] = e0r + e2r; o[1] = e0i + e2i;
                const V4 t1r = e1r + e3r, t1i = e1i + e3i, t2r = e0r - e2r, t2i = e0i - e2i, t3r = e1r - e3r, t3i = e1i - e3i;
                if (p == 0) {                // no rotation (the whole last pass)
                    o[2 * s] = t1r; o[2 * s + 1] = t1i; o[4 * s] = t2r; o[4 * s + 1] = t2i; o[6 * s] = t3r; o[6 * s + 1] = t3i;
                    continue;
                }
                o[2 * s] = t1r * w1r - t1i * w1i; o[2 * s + 1] = t1r * w1i + t1i * w1r;
                o[4 * s] = t2r * w2r - t2i * w2i; o[4 * s + 1] = t2r * w2i + t2i * w2r;
                o[6 * s] = t3r * w3r - t3i * w3i; o[6 * s + 1] = t3r * w3i + t3i * w3r;
            }
        }
        std::swap(x, y);
    }
    if (l == 2) {
        for (int i = 0; i < s; i++) {
            const V4 ar = x[2 * i], ai = x[2 * i + 1], br = x[2 * (s + i)], bi = x[2 * (s + i) + 1];
            y[2 * i] = ar + br; y[2 * i + 1] = ai + bi;
            y[2 * (s + i)] = ar - br; y[2 * (s + i) + 1] = ai - bi;
        }
        std::swap(x, y);
    }
    return x;
}

DECT2_SIMD_BODY void transpose4(V4* v) {
    const V4 a = IONO_SHUF(v[0], v[1], 0, 4, 1, 5), b = IONO_SHUF(v[0], v[1], 2, 6, 3, 7);
    const V4 c = IONO_SHUF(v[2], v[3], 0, 4, 1, 5), d = IONO_SHUF(v[2], v[3], 2, 6, 3, 7);
    v[0] = IONO_SHUF(a, c, 0, 1, 4, 5); v[1] = IONO_SHUF(a, c, 2, 3, 6, 7);
    v[2] = IONO_SHUF(b, d, 0, 1, 4, 5); v[3] = IONO_SHUF(b, d, 2, 3, 6, 7);
}

// X[k + n1 m] = sum_b exp(-j 2 pi b m / n2) exp(-j 2 pi b k / n) sum_a x[n2 a + b] exp(-j 2 pi a k / n1)
DECT2_SIMD_BODY void powerSpectrumBody(PowerSpectrum::Plan& P, const float* re, const float* im, float* pw, float* blockMax) {
    const int n1 = P.n1, n2 = P.n2, n = n1 * n2;
    V4 bufA[512], bufB[512], in[4][512];
    float* mid = P.mid.data();
    for (int b = 0; b < n2; b += 4) {
        if ((b & 15) == 0)                   // a cache line of every row at once: the rows are a power of two apart and push each other out
            for (int a = 0; a < n1; a++)
                for (int g = 0; g < 4; g++) { in[g][2 * a] = load(re + n2 * a + b + 4 * g); in[g][2 * a + 1] = load(im + n2 * a + b + 4 * g); }
        const V4* y = shortForward(in[b / 4 & 3], bufB, n1, P.tw1.data());
        const float *hi = P.twHi.data() + (size_t)(b / 4) * (size_t)(n1 / 16) * 8, *lo = P.twLo.data() + (size_t)(b / 4) * 128;
        for (int k = 0; k < n1; k += 4) {
            const V4 hr = load(hi + k / 16 * 8), hm = load(hi + k / 16 * 8 + 4);
            V4 r[4], i[4];
            for (int q = 0; q < 4; q++) {
                const float* e = lo + ((k + q) & 15) * 8;
                const V4 lr = load(e), li = load(e + 4), wr = hr * lr - hm * li, wi = hr * li + hm * lr;
                const V4 yr = y[2 * (k + q)], yi = y[2 * (k + q) + 1];
                r[q] = yr * wr - yi * wi; i[q] = yr * wi + yi * wr;
            }
            transpose4(r); transpose4(i);
            float* o = mid + (size_t)(k / 4 * n2 + b) * 8;
            for (int q = 0; q < 4; q++) { store(o + 8 * q, r[q]); store(o + 8 * q + 4, i[q]); }
        }
    }
    float* mx = P.maxima.data();
    std::fill(mx, mx + n / kPeakBlock * 4, 0.0f);
    for (int k = 0; k < n1; k += 4) {
        const float* s = mid + (size_t)(k / 4 * n2) * 8;
        for (int b = 0; b < 2 * n2; b++) bufA[b] = load(s + 4 * b);
        const V4* y = shortForward(bufA, bufB, n2, P.tw2.data());
        for (int m = 0; m < n2; m++) {
            const int j = k + n1 * ((m + n2 / 2) & (n2 - 1));
            const V4 v = y[2 * m] * y[2 * m] + y[2 * m + 1] * y[2 * m + 1];
            store(pw + j, v);
            float* t = mx + j / kPeakBlock * 4;
            const V4 o = load(t);
            store(t, v > o ? v : o);
        }
    }
    for (int b = 0; b < n / kPeakBlock; b++, mx += 4) blockMax[b] = std::max(std::max(mx[0], mx[1]), std::max(mx[2], mx[3]));
}

// one run of kChirpRun samples from the phasors z and w; the sum of x[k] z_k
DECT2_SIMD_BODY void chirpRunBody(const float* p, cd z, cd w, cd w16, const ChirpSteps& c, double* out) {
    // z w^k for lanes 0 .. 3, then w^4 at a time
    const cd w2 = w * w, w4 = w2 * w2, z1 = z * w, z2 = z * w2, z3 = z1 * w2;
    V4 lr = {(float)z.real(), (float)z1.real(), (float)z2.real(), (float)z3.real()};
    V4 li = {(float)z.imag(), (float)z1.imag(), (float)z2.imag(), (float)z3.imag()};
    const V4 w4r = all((float)w4.real()), w4i = all((float)w4.imag()), sr = all((float)w16.real()), si = all((float)w16.imag());
    const V4 dr = all(c.dr), di = all(c.di);
    V4 zr[4], zi[4], wr[4], wi[4], ar[4], ai[4];
    for (int v = 0; v < 4; v++) {
        const V4 qr = load(c.qr + 4 * v), qi = load(c.qi + 4 * v), tr = load(c.sr + 4 * v), ti = load(c.si + 4 * v);
        zr[v] = lr * qr - li * qi; zi[v] = lr * qi + li * qr;
        wr[v] = sr * tr - si * ti; wi[v] = sr * ti + si * tr;
        ar[v] = ai[v] = all(0);
        const V4 nr = lr * w4r - li * w4i; li = lr * w4i + li * w4r; lr = nr;
    }
    for (int k = 0; k < kChirpRun; k += 16, p += 32) {
        for (int v = 0; v < 4; v++) {
            const V4 a = load(p + 8 * v), b = load(p + 8 * v + 4);
            const V4 r = IONO_SHUF(a, b, 0, 2, 4, 6), i = IONO_SHUF(a, b, 1, 3, 5, 7);
            ar[v] += r * zr[v] - i * zi[v]; ai[v] += r * zi[v] + i * zr[v];
            const V4 nz = zr[v] * wr[v] - zi[v] * wi[v]; zi[v] = zr[v] * wi[v] + zi[v] * wr[v]; zr[v] = nz;
            const V4 nw = wr[v] * dr - wi[v] * di; wi[v] = wr[v] * di + wi[v] * dr; wr[v] = nw;
        }
    }
    out[0] += sum((ar[0] + ar[1]) + (ar[2] + ar[3]));
    out[1] += sum((ai[0] + ai[1]) + (ai[2] + ai[3]));
}

DECT2_SIMD_BODY size_t chirpRunsBody(const float* p, size_t n, cd& z, cd& w, const ChirpSteps& c, double* out) {
    size_t k = 0;
    if (n < (size_t)kChirpRun) return 0;
    cd w16 = w, wRun;                        // w^16 and w^kChirpRun, kept up to date from run to run
    for (int e = 1; e < 16; e *= 2) w16 *= w16;
    wRun = w16;
    for (int e = 16; e < kChirpRun; e *= 2) wRun *= wRun;
    for (; k + kChirpRun <= n; k += kChirpRun) {
        chirpRunBody(p + 2 * k, z, w, w16, c, out);
        z *= wRun * c.zRun; w *= c.dwRun; w16 *= c.dw16; wRun *= c.dwRun2;
    }
    return k;
}
DECT2_AVX2_DISPATCH(size_t, chirpRuns, (const float* p, size_t n, cd& z, cd& w, const ChirpSteps& c, double* out), (p, n, z, w, c, out))

} // namespace

DECT2_AVX2_DISPATCH(double, windowSplit, (const std::complex<float>* x, const float* win, size_t n, float* re, float* im), (x, win, n, re, im))
namespace {
DECT2_AVX2_DISPATCH(void, powerSpectrum, (PowerSpectrum::Plan& P, const float* re, const float* im, float* pw, float* blockMax), (P, re, im, pw, blockMax))

std::vector<float> shortTwiddles(int n) {
    std::vector<float> t;
    for (int l = n; l >= 4; l >>= 2)
        for (int p = 0; p < l / 4; p++)
            for (int m = 1; m <= 3; m++) { t.push_back((float)std::cos(2 * M_PI * p * m / l)); t.push_back((float)-std::sin(2 * M_PI * p * m / l)); }
    return t;
}
} // namespace

PowerSpectrum::PowerSpectrum(int n) {
    int log2n = 0;
    while ((1 << log2n) < n) log2n++;
    p_.n1 = 1 << ((log2n + 1) / 2); p_.n2 = n / p_.n1;
    p_.tw1 = shortTwiddles(p_.n1); p_.tw2 = shortTwiddles(p_.n2);
    auto four = [&](std::vector<float>& t, int b, int k) {
        for (int q = 0; q < 4; q++) t.push_back((float)std::cos(2 * M_PI * (b + q) * k / n));
        for (int q = 0; q < 4; q++) t.push_back((float)-std::sin(2 * M_PI * (b + q) * k / n));
    };
    for (int b = 0; b < p_.n2; b += 4) {
        for (int k = 0; k < p_.n1; k += 16) four(p_.twHi, b, k);
        for (int k = 0; k < 16; k++) four(p_.twLo, b, k);
    }
    p_.mid.resize((size_t)n * 2); p_.maxima.resize((size_t)(n / kPeakBlock) * 4);
}
void PowerSpectrum::run(const float* re, const float* im, float* pw, float* blockMax) { powerSpectrum(p_, re, im, pw, blockMax); }

ChirpSteps::ChirpSteps(cd d) : dw(d) {
    const double beta = std::arg(d);
    auto rot = [&](double m) { return std::polar(1.0, beta * m); };
    dwRun = rot(kChirpRun); zRun = rot(0.5 * kChirpRun * (kChirpRun - 1));
    dw16 = rot(16.0 * kChirpRun); dwRun2 = rot((double)kChirpRun * kChirpRun);
    for (int k = 0; k < 16; k++) {
        const cd q = rot(0.5 * k * (k - 1)), s = rot(16.0 * k + 120);
        qr[k] = (float)q.real(); qi[k] = (float)q.imag(); sr[k] = (float)s.real(); si[k] = (float)s.imag();
    }
    const cd t = rot(256);
    dr = (float)t.real(); di = (float)t.imag();
}

void dechirpFast(const std::complex<float>* x, size_t n, cd& z, cd& w, const ChirpSteps& c, cd& acc) {
    double s[2] = {0, 0};
    const size_t k = chirpRuns(reinterpret_cast<const float*>(x), n, z, w, c, s);
    acc += cd(s[0], s[1]);
    dechirpScalar(x + k, n - k, z, w, c.dw, acc);
}

} // namespace dect2::iono
