// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Linear sweeps and their traces: see specan_power.h
#include "specan_power.h"
#include "specan_cells.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace {
typedef float V4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));

DECT2_SIMD_BODY void db4(const float* p, float* db) {
    V4 v;
    std::memcpy(&v, p, 16);
    const V4 one = {1, 1, 1, 1}, root2 = {1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f}, floor4 = {kSaFloor, kSaFloor, kSaFloor, kSaFloor};
    const V4 low = {-200, -200, -200, -200};
    const I4 u = (I4)v;
    V4 m = (V4)((u & 0x007FFFFF) | 0x3F800000);              // the mantissa, 1 .. 2
    const I4 hi = m > root2;                                 // fold to 0.707 .. 1.414
    m -= (V4)(hi & (I4)(m * 0.5f));
    const V4 e = __builtin_convertvector(((u >> 23) & 255) - 127 - hi, V4);
    const V4 z = (m - one) / (m + one), z2 = z * z;
    const V4 l2 = 2.88539008f * z * (one + z2 * (1.f / 3 + z2 * (1.f / 5 + z2 * (1.f / 7))));
    const V4 r = 3.01029996f * (e + l2);
    const I4 empty = v <= floor4;
    v = (V4)((empty & (I4)low) | (~empty & (I4)r));
    std::memcpy(db, &v, 16);
}
DECT2_SIMD_BODY void powerDbBody(const float* p, float* db, size_t n) {
    size_t i = 0;
    for (; i + 4 <= n; i += 4) db4(p + i, db + i);
    if (i == n) return;
    float a[4] = {1, 1, 1, 1}, b[4];
    std::memcpy(a, p + i, (n - i) * sizeof(float));
    db4(a, b);
    std::memcpy(db + i, b, (n - i) * sizeof(float));
}
DECT2_AVX2_DISPATCH(void, powerDb, (const float* p, float* db, size_t n), (p, db, n))

// peak = max(peak, p), avg += (p - avg) k; n a multiple of 4
DECT2_SIMD_BODY void holdBody(const float* __restrict p, float* __restrict peak, float* __restrict avg, size_t n, float k) {
    for (size_t i = 0; i < n; i += 4) {
        V4 v, a, b;
        std::memcpy(&v, p + i, 16); std::memcpy(&a, peak + i, 16); std::memcpy(&b, avg + i, 16);
        const I4 up = v > a;
        a = (V4)((up & (I4)v) | (~up & (I4)a));
        b += (v - b) * k;
        std::memcpy(peak + i, &a, 16); std::memcpy(avg + i, &b, 16);
    }
}
DECT2_AVX2_DISPATCH(void, hold, (const float* p, float* peak, float* avg, size_t n, float k), (p, peak, avg, n, k))
} // namespace

void saPowerDb(const float* p, float* db, size_t n) { powerDb(p, db, n); }

void SaStepMap::build(const SaGrid& g, double lo, double rate, size_t n, double usable, const uint32_t* order) {
    grid.clear(); bin.clear(); scale.clear();
    from.assign(1, 0u);
    saStepCells(g, lo, rate, n, usable, 0, [&](size_t k, size_t i0, size_t i1) {
        grid.push_back((uint32_t)k);
        for (size_t i = i0; i <= i1; i++) bin.push_back(order[i]);
        from.push_back((uint32_t)bin.size());
        scale.push_back(1.f / (float)(i1 - i0 + 1));
    });
}

void SaStepMap::apply(const float* pow, float* out) const {
    const uint32_t* b = bin.data();
    const uint32_t* f = from.data();
    for (size_t r = 0; r < grid.size(); r++) {
        float s = pow[b[f[r]]];
        for (uint32_t j = f[r] + 1; j < f[r + 1]; j++) s += pow[b[j]];
        out[grid[r]] = std::max(s * scale[r], kSaFloor);
    }
}

int saRemoveSpursPower(float* p, size_t n, const SaGrid& g, const std::vector<double>& los, double widthHz) {
    // -199 dB and 3 dB: what saRemoveSpurs calls an empty bin and a spur
    return saSpurs(p, (long)n, g, los, widthHz, 1.2589254e-20f, [](float med) { return med * 1.99526231f; });
}

void SaPowerTraces::reset(size_t bins) {
    for (SaFloats* f : {&next_, &live_, &peak_, &avg_}) f->assign(bins, kSaFloor);
    sweeps_ = 0;
}

void SaPowerTraces::update() {
    sweeps_++;
    if (sweeps_ == 1) {
        std::copy(next_.data(), next_.data() + next_.padded(), peak_.data());
        std::copy(next_.data(), next_.data() + next_.padded(), avg_.data());
    } else hold(next_.data(), peak_.data(), avg_.data(), next_.padded(), 1.f / (float)std::min<uint64_t>(sweeps_, (uint64_t)std::max(1, avgN)));
    live_.swap(next_);
}

void SaPowerTraces::resetPeak() { std::copy(live_.data(), live_.data() + live_.padded(), peak_.data()); }

} // namespace dect2
