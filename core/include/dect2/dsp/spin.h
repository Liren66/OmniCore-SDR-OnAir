// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// out[i] = in[i] e^{j (phase + i step)}, in vectors: the turn inside a block of 64 comes from a table that is the same for every block, the
// turn of the block from a phase in double precision. in and out may be the same.
#pragma once
#include <cmath>
#include <complex>
#include <cstddef>

namespace dect2::dsp {

inline void spin(const std::complex<float>* in, std::complex<float>* out, size_t n, double phase, double step) {
    constexpr size_t B = 64;
    float tr[B], ti[B];
    for (size_t k = 0; k < B; k++) { tr[k] = (float)std::cos(step * (double)k); ti[k] = (float)std::sin(step * (double)k); }
    const float* a = reinterpret_cast<const float*>(in);
    float* o = reinterpret_cast<float*>(out);
    for (size_t i = 0; i < n; i += B, a += 2 * B, o += 2 * B) {
        const double p = phase + step * (double)i;
        const float c = (float)std::cos(p), s = (float)std::sin(p);
        const size_t m = n - i < B ? n - i : B;
        float re[B], im[B];
        for (size_t k = 0; k < m; k++) {
            const float wr = tr[k] * c - ti[k] * s, wi = tr[k] * s + ti[k] * c;
            re[k] = a[2 * k] * wr - a[2 * k + 1] * wi;
            im[k] = a[2 * k] * wi + a[2 * k + 1] * wr;
        }
        for (size_t k = 0; k < m; k++) { o[2 * k] = re[k]; o[2 * k + 1] = im[k]; }
    }
}

} // namespace dect2::dsp
