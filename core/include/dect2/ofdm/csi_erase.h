// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Narrowband-interferer erasure for the OFDM TV receivers (DVB-T, DVB-T2, ISDB-T).
//
// The receivers already weight every cell by its channel state (n0 = noise / |H|^2, so a faded carrier gives soft values of low reliability).
// What that cannot see is a carrier that is bad for another reason: a CW tone, an analogue carrier or LTE leakage lands on a few carriers and
// adds power that the pilot-based noise estimate (spread over the whole channel) does not contain. This tracker watches each carrier's
// equalised power over time. Data cells have unit mean power (all the constellations are normalised), so a carrier whose slow average
// power sits well above 1 + 2 n0 is carrying something that is not signal plus the common noise; its noise variance is raised by the
// excess (and the cell erased when the excess is huge). On clean carriers nothing changes (the threshold is several sigma of the average).
// DECT2_OFDM_NO_ERASE=1 switches it off, DECT2_OFDM_FLAT_N0=1 additionally drops the channel-state weighting (both for A/B tests only).
#pragma once
#include <cstdint>
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <vector>

namespace dect2::ofdm {

inline bool envOn(const char* name) { const char* v = getenv(name); return v && *v && *v != '0'; }

class CarrierInterference {
public:
    CarrierInterference() : off_(envOn("DECT2_OFDM_NO_ERASE")) {}
    void reset(int K) { st_.assign((size_t)K, {}); lastErased_ = 0; }
    bool enabled() const { return !off_; }
    void setEnabled(bool on) { off_ = !on; }
    // eq: equalised cells of one symbol; n0: their noise variance per real dimension (raised in place); idx: carrier of each cell (null: 0..n-1)
    void apply(const std::complex<float>* eq, float* n0, const int* idx, int n, int K) {
        run(n, K, [&](int i) { return idx ? idx[i] : i; }, [&](int i, int) { return eq[i]; }, [&](int i, int) -> float& { return n0[i]; });
    }
    // the same with eq and n0 indexed by carrier: only the n carriers in idx are looked at
    void applyAt(const std::complex<float>* eq, float* n0, const int* idx, int n, int K) {
        run(n, K, [&](int i) { return idx[i]; }, [&](int, int k) { return eq[k]; }, [&](int, int k) -> float& { return n0[k]; });
    }
private:
    template <class Idx, class Eq, class N0>
    void run(int n, int K, Idx idx, Eq eq, N0 n0At) {
        if (off_) return;
        if ((int)st_.size() != K) reset(K);
        int erased = 0;
        for (int i = 0; i < n; i++) {
            const int k = idx(i);
            if (k < 0 || k >= K) continue;
            float& n0 = n0At(i, k);
            if (n0 > 1e3f) continue;   // an already erased cell tells nothing about the carrier
            Carrier& c = st_[(size_t)k];
            const float nz = 2.f * n0, p = std::min(std::norm(eq(i, k)), 40.f * (1.f + nz));
            const float a = c.cnt >= kSettled ? kAlpha : 1.f / (float)(c.cnt + 1);
            c.pw += a * (p - c.pw);
            c.nz += a * (nz - c.nz);
            if (c.cnt < kSettled && c.cnt++ < kWarm) continue;
            const float expect = 1.f + c.nz;
            if (c.pw < kThresh * expect) continue;
            if (c.pw > kErase * expect) n0 = 1e6f;
            else n0 += 0.5f * (c.pw - expect);
            erased++;
        }
        lastErased_ = erased;
    }
    static constexpr float kAlpha = 1.f / 32.f, kThresh = 1.6f, kErase = 10.f;
    static constexpr uint16_t kWarm = 24, kSettled = 31;   // from the 32nd cell on the average has its full length
    bool off_ = false;
    struct Carrier { float pw = 0, nz = 0; uint32_t cnt = 0; };   // slow averages of a carrier and the cells seen so far
    std::vector<Carrier> st_;
    int lastErased_ = 0;
};

}  // namespace dect2::ofdm
