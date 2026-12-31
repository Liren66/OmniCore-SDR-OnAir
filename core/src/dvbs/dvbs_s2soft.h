// DVB-S2 receiver: the phase detectors of the carrier loop and of the phase refinement, four symbols at a time. Internal.
#pragma once
#include "dvbs_s2refine.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace dvbs {

namespace {
typedef float V4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));
DECT2_SIMD_BODY V4 all4(float f) { return V4{f, f, f, f}; }
DECT2_SIMD_BODY V4 flip4(V4 v, I4 sign) { return (V4)((I4)v ^ sign); }
const I4 kSignBit = {INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN};

// tanh of 4 values, less than 0.0015 off: a quotient of two polynomials that reaches 1 at 3.64, where the argument is held
DECT2_SIMD_BODY V4 tanh4(V4 x) {
    const V4 top = all4(3.64f);
    x = x > top ? top : x;
    x = x < -top ? -top : x;
    const V4 q = x * x;
    return x * (945.f + q * (105.f + q)) / (945.f + q * (420.f + q * 15.f));
}

// Four symbols, split into the two axes and back
DECT2_SIMD_BODY void load4(const float* p, V4& re, V4& im) {
    V4 a, b;
    std::memcpy(&a, p, 16); std::memcpy(&b, p + 4, 16);
    re = __builtin_shufflevector(a, b, 0, 2, 4, 6); im = __builtin_shufflevector(a, b, 1, 3, 5, 7);
}
DECT2_SIMD_BODY void store4(float* p, V4 re, V4 im) {
    const V4 a = __builtin_shufflevector(re, im, 0, 4, 1, 5), b = __builtin_shufflevector(re, im, 2, 6, 3, 7);
    std::memcpy(p, &a, 16); std::memcpy(p + 4, &b, 16);
}

// The detectors: x conj(E) for 4 symbols, E the point expected from the symbol and the noise
struct QpskSoft {
    V4 g;
    explicit QpskSoft(float invS) : g(all4(dect2::math::k1OverSqrt2f * invS)) {}
    DECT2_SIMD_MEMBER_BODY void operator()(V4 xr, V4 xi, V4& ar, V4& ai) const {
        const V4 er = tanh4(g * xr), ei = tanh4(g * xi);     // the common factor of both axes is left out: only the angle of the sum is used
        ar = xr * er + xi * ei; ai = xi * er - xr * ei;
    }
};
// 8PSK: the symbol is folded into the eighth of the plane between the points at 0 and 45 degrees, the two nearest ones there. The fold does not change
// the part along E; each mirror turns the sign of the part across it.
struct Psk8Soft {
    V4 g;
    explicit Psk8Soft(float invS) : g(all4(0.5f * invS)) {}
    DECT2_SIMD_MEMBER_BODY void operator()(V4 xr, V4 xi, V4& ar, V4& ai) const {
        const V4 s = all4(dect2::math::k1OverSqrt2f);
        const V4 a = (V4)((I4)xr & ~kSignBit), b = (V4)((I4)xi & ~kSignBit);
        const I4 swap = b > a;
        const V4 u = swap ? b : a, v = swap ? a : b;
        const V4 w = 0.5f - 0.5f * tanh4(g * (u - s * (u + v)));       // the share of the point at 45 degrees
        const V4 er = 1.f - (1.f - s) * w, ei = s * w;
        ar = u * er + v * ei;
        ai = flip4(v * er - u * ei, ((I4)xr ^ (I4)xi ^ swap) & kSignBit);
    }
};
// Any other constellation: the two nearest points come from the grid as their middle and half their distance, E = middle + half tanh(...)
struct PairSoft {
    const NearestPoint& np;
    V4 g;
    PairSoft(const NearestPoint& n, float invS) : np(n), g(all4(invS)) {}
    DECT2_SIMD_MEMBER_BODY void operator()(V4 xr, V4 xi, V4& ar, V4& ai) const {
        V4 p[4];
        for (int i = 0; i < 4; i++) std::memcpy(&p[i], np.pair(xr[i], xi[i]), 16);
        const V4 a = __builtin_shufflevector(p[0], p[1], 0, 4, 1, 5), b = __builtin_shufflevector(p[2], p[3], 0, 4, 1, 5);
        const V4 c = __builtin_shufflevector(p[0], p[1], 2, 6, 3, 7), d = __builtin_shufflevector(p[2], p[3], 2, 6, 3, 7);
        const V4 mr = __builtin_shufflevector(a, b, 0, 1, 4, 5), mi = __builtin_shufflevector(a, b, 2, 3, 6, 7);
        const V4 hr = __builtin_shufflevector(c, d, 0, 1, 4, 5), hi = __builtin_shufflevector(c, d, 2, 3, 6, 7);
        const V4 t = tanh4(g * ((xr - mr) * hr + (xi - mi) * hi));
        const V4 er = mr + t * hr, ei = mi + t * hi;
        ar = xr * er + xi * ei; ai = xi * er - xr * ei;
    }
};
// A constellation of several rings with little noise: E is the nearest point divided by its power, so that the part across is the angle on every ring
struct RingHard {
    const NearestPoint& np;
    explicit RingHard(const NearestPoint& n) : np(n) {}
    DECT2_SIMD_MEMBER_BODY void operator()(V4 xr, V4 xi, V4& ar, V4& ai) const {
        const cf32* const c = np.points();
        float e[8];
        for (int i = 0; i < 4; i++) std::memcpy(e + 2 * i, &c[np.index(xr[i], xi[i])], 8);
        V4 er, ei;
        load4(e, er, ei);
        const V4 pw = er * er + ei * ei, low = all4(1e-3f), g = 1.f / (pw > low ? pw : low);
        ar = (xr * er + xi * ei) * g; ai = (xi * er - xr * ei) * g;
    }
};

// Turns 4 symbols by -R times 90 degrees: the PL descrambling, R (0 to 3) from the sequence of the frame
DECT2_SIMD_BODY void descramble4(const uint8_t* r, V4& re, V4& im) {
    const I4 q = {r[0], r[1], r[2], r[3]}, odd = -(q & 1);
    const I4 a = (I4)re, b = (I4)im;
    re = (V4)(((b & odd) | (a & ~odd)) ^ ((q & 2) << 30));
    im = (V4)(((a & odd) | (b & ~odd)) ^ (((q + 1) & 2) << 30));
}
DECT2_SIMD_BODY float sum4(V4 v) { return (v[0] + v[1]) + (v[2] + v[3]); }
} // namespace

} // namespace dvbs
} // namespace dect2
