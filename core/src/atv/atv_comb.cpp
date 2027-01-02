// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analogue TV NTSC line comb: see dect2/atv/atv_comb.h.
#include "dect2/atv/atv_comb.h"
#include "atv_fm_kernels.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

namespace {
constexpr double kPiC = 3.14159265358979323846;

// Windowed-sinc weights of the samples i0 - 7 .. i0 + 8 for a point frac (0 <= frac < 1) after i0, normalised to unit gain.
void fracTaps(double frac, float w[kCombTaps]) {
    double v[kCombTaps], sum = 0;
    for (int j = 0; j < kCombTaps; j++) {
        const double d = frac - (double)(j - 7);            // distance from the point to that sample
        const double sinc = std::fabs(d) < 1e-9 ? 1.0 : std::sin(kPiC * d) / (kPiC * d);
        const double win = std::fabs(d) >= 8.5 ? 0.0 : 0.5 * (1.0 + std::cos(kPiC * d / 8.5));
        v[j] = sinc * win;
        sum += v[j];
    }
    for (int j = 0; j < kCombTaps; j++) w[j] = (float)(v[j] / sum);
}
} // namespace

void combPrevLine(const float* ring, uint64_t mask, double pos0, size_t n, float* out) {
    const int64_t i0 = (int64_t)std::floor(pos0);
    float w[kCombTaps];
    fracTaps(pos0 - (double)i0, w);                          // the fraction is the same for every sample of the line
    constexpr size_t kBlk = 512;
    float line[kBlk + kCombTaps];
    for (size_t at = 0; at < n; at += kBlk) {
        const size_t m = std::min(kBlk, n - at), from = (size_t)((uint64_t)(i0 + (int64_t)at - 7) & mask);
        const float* src = ring + from;
        if (from + m + kCombTaps > mask + 1) {               // the ring ends inside this piece
            for (size_t k = 0; k < m + kCombTaps - 1; k++) line[k] = ring[(from + k) & mask];
            src = line;
        }
        fmvec::decimFir(src, w, kCombTaps, 1, out + at, m);
    }
}

namespace {
// the output k from the energies of the disagreement (ed) and of both (ec, eb) around it: near 0 the comb is right, near 1 it is not
inline float combMix(float ed, float ec, float eb, float comb, float band) {
    const float r = ed / (ec + eb + 1e-6f);
    const float s = std::min(1.f, std::max(0.f, (0.5f - r) / 0.25f));       // 1 = comb, 0 = band-pass, smooth in between
    return s * comb + (1.f - s) * band;
}

DECT2_SIMD_BODY void combChromaBody(const float* cur, const float* prev, const float* bp, float* out, size_t n, size_t h) {
    using fmvec::Vec8i;
    const Vec8f zero = {}, one = zero + 1.f;
    constexpr size_t kPiece = 256, kReach = 16;
    size_t k = 0;
    while (k < n) {
        if (k >= h && h <= kReach && k + 8 + h <= n) {       // the middle: the energies once for each sample, summed in pairs over the window
            const size_t m = std::min(kPiece, (n - h - k) & ~(size_t)7), ne = m + 2 * h;
            float ed[kPiece + 2 * kReach + 16], et[kPiece + 2 * kReach + 16], pd[kPiece + 2 * kReach + 16], pt[kPiece + 2 * kReach + 16];
            const float *cu = cur + k - h, *pr = prev + k - h, *ba = bp + k - h;
            for (size_t j = 0; j < ne; j++) { const float c = 0.5f * (cu[j] - pr[j]), p = ba[j], d = c - p; ed[j] = d * d; et[j] = c * c + p * p; }
            for (size_t j = 0; j + 1 < ne; j++) { pd[j] = ed[j] + ed[j + 1]; pt[j] = et[j] + et[j + 1]; }
            for (size_t i = 0; i < m; i += 8) {
                Vec8f sd, st, u, v, p;
                DECT2_VEC_LOAD(sd, ed + i + 2 * h); DECT2_VEC_LOAD(st, et + i + 2 * h);
                for (size_t j = 0; j < 2 * h; j += 2) { DECT2_VEC_LOAD(u, pd + i + j); DECT2_VEC_LOAD(v, pt + i + j); sd += u; st += v; }
                DECT2_VEC_LOAD(u, cur + k + i); DECT2_VEC_LOAD(v, prev + k + i); DECT2_VEC_LOAD(p, bp + k + i);
                Vec8f s = (0.5f - sd / (st + 1e-6f)) * 4.f;
                s = (Vec8f)((Vec8i)s & (Vec8i)(s > zero));   // 0 .. 1, not a number: 0
                const Vec8i in = (Vec8i)(s < one);
                s = (Vec8f)(((Vec8i)s & in) | ((Vec8i)one & ~in));
                const Vec8f r = s * (0.5f * (u - v)) + (1.f - s) * p;
                DECT2_VEC_STORE(out + k + i, r);
            }
            k += m;
            continue;
        }
        if (k < h || k + 8 + h > n) {                        // the ends of the line: one output at a time over what there is
            const size_t a = k >= h ? k - h : 0, b = std::min(n - 1, k + h);
            float ed = 0.f, ec = 0.f, eb = 0.f;
            for (size_t j = a; j <= b; j++) {
                const float c = 0.5f * (cur[j] - prev[j]), p = bp[j], d = c - p;
                ed += d * d; ec += c * c; eb += p * p;
            }
            out[k] = combMix(ed, ec, eb, 0.5f * (cur[k] - prev[k]), bp[k]);
            k++;
            continue;
        }
        Vec8f ed = {}, ec = {}, eb = {}, u, v, p;
        for (size_t j = k - h; j <= k + h; j++) {
            DECT2_VEC_LOAD(u, cur + j); DECT2_VEC_LOAD(v, prev + j); DECT2_VEC_LOAD(p, bp + j);
            const Vec8f c = 0.5f * (u - v), d = c - p;
            ed += d * d; ec += c * c; eb += p * p;
        }
        DECT2_VEC_LOAD(u, cur + k); DECT2_VEC_LOAD(v, prev + k); DECT2_VEC_LOAD(p, bp + k);
        Vec8f s = (0.5f - ed / (ec + eb + 1e-6f)) / 0.25f;
        s = (Vec8f)((Vec8i)s & (Vec8i)(s > zero));           // 0 .. 1, not a number: 0
        const Vec8i in = (Vec8i)(s < one);
        s = (Vec8f)(((Vec8i)s & in) | ((Vec8i)one & ~in));
        const Vec8f r = s * (0.5f * (u - v)) + (1.f - s) * p;
        DECT2_VEC_STORE(out + k, r);
        k += 8;
    }
}
DECT2_AVX2_DISPATCH(void, combChroma, (const float* cur, const float* prev, const float* bp, float* out, size_t n, size_t h), (cur, prev, bp, out, n, h))
} // namespace

void ntscCombChroma(const float* cur, const float* prev, const float* bp, float* out, size_t n, int half) {
    combChroma(cur, prev, bp, out, n, (size_t)std::max(0, half));
}

} // namespace dect2
