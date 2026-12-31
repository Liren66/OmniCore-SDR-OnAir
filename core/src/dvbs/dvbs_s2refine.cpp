// DVB-S2 receiver: decisions and phase refinement, see dvbs_s2refine.h.
#include "dvbs_s2refine.h"
#include "dect2/dvbs/dvbs_s2.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"

namespace dect2 {
namespace dvbs {

void NearestPoint::build(const cf32* p, int count) {
    pts_ = p; n_ = count;
    pairs_.clear();
    float mx = 0.f;
    for (int i = 0; i < count; i++) mx = std::max(mx, std::abs(p[i]));
    lim_ = std::max(1.5f, mx * 1.35f);
    grid_ = count <= 32 ? 128 : count <= 64 ? 256 : 512;
    scale_ = (float)grid_ / (2.f * lim_);
    idx_.assign((size_t)grid_ * grid_, 0);
    idx2_.assign((size_t)grid_ * grid_, 0);
    pairIdx_.assign((size_t)grid_ * grid_, 0);
    std::map<int, uint16_t> known;
    for (int iy = 0; iy < grid_; iy++)
        for (int ix = 0; ix < grid_; ix++) {
            const float re = ((float)ix + 0.5f) / scale_ - lim_, im = ((float)iy + 0.5f) / scale_ - lim_;
            float bd = 1e30f, bd2 = 1e30f; int bi = 0, bi2 = 0;
            for (int i = 0; i < count; i++) {
                const float a = re - p[i].real(), b = im - p[i].imag(), d = a * a + b * b;
                if (d < bd) { bd2 = bd; bi2 = bi; bd = d; bi = i; }
                else if (d < bd2) { bd2 = d; bi2 = i; }
            }
            idx_[(size_t)iy * grid_ + (size_t)ix] = (uint8_t)bi;
            idx2_[(size_t)iy * grid_ + (size_t)ix] = (uint8_t)bi2;
            const auto at = known.emplace(bi * count + bi2, (uint16_t)known.size());
            if (at.second) {
                const cf32 m = 0.5f * (p[bi] + p[bi2]), h = 0.5f * (p[bi] - p[bi2]);
                pairs_.insert(pairs_.end(), {m.real(), m.imag(), h.real(), h.imag()});
            }
            pairIdx_[(size_t)iy * grid_ + (size_t)ix] = at.first->second;
        }
}

void NearestPoint::indexN(const cf32* x, int n, float gain, uint8_t* out) const {
    const float* f = reinterpret_cast<const float*>(x);
    const float a = scale_ * gain, b = lim_ * scale_;
    const int g = grid_, top = g - 1;
    int32_t at[64];
    for (int i = 0; i < n; i += 64) {
        const int m = std::min(64, n - i);
        const float* p = f + 2 * (size_t)i;
        for (int k = 0; k < m; k++) {
            int ix = (int)(p[2 * k] * a + b), iy = (int)(p[2 * k + 1] * a + b);
            ix = ix < 0 ? 0 : ix > top ? top : ix;
            iy = iy < 0 ? 0 : iy > top ? top : iy;
            at[k] = iy * g + ix;
        }
        for (int k = 0; k < m; k++) out[i + k] = idx_[(size_t)at[k]];
    }
}

const NearestPoint& nearestPoint(int mod, int rate) {
    static std::mutex mu;
    static std::map<int, NearestPoint*> cache;
    std::lock_guard<std::mutex> lk(mu);
    const int key = mod < 2 && !s2IsS2x(rate) ? mod * 1000 : mod * 1000 + rate;
    auto it = cache.find(key);
    if (it != cache.end()) return *it->second;
    auto* np = new NearestPoint();          // kept for the life of the program: callers keep references
    np->build(s2Constellation(mod, rate), s2ConstellationSize(mod));
    cache[key] = np;
    return *np;
}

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

// The sum of x conj(E) over each block of W symbols (the last block takes the rest as well)
template <class Soft>
void blockSums(const float* x, int n, int W, int nb, const Soft& soft, float* sr, float* si) {
    for (int b = 0; b < nb; b++) {
        const float* p = x + 2 * (size_t)b * (size_t)W;
        const int cnt = b == nb - 1 ? n - b * W : W;
        V4 ar = {}, ai = {}, xr, xi, r, i;
        int k = 0;
        for (; k + 4 <= cnt; k += 4) {
            load4(p + 2 * k, xr, xi);
            soft(xr, xi, r, i);
            ar += r; ai += i;
        }
        if (k < cnt) {           // the rest of the block, filled up with zeros: they add nothing to the sums
            float rest[8] = {};
            std::memcpy(rest, p + 2 * k, sizeof(float) * 2 * (size_t)(cnt - k));
            load4(rest, xr, xi);
            soft(xr, xi, r, i);
            ar += r; ai += i;
        }
        sr[b] = ar[0] + ar[1] + ar[2] + ar[3];
        si[b] = ai[0] + ai[1] + ai[2] + ai[3];
    }
}

// Turns `cnt` symbols back by a phasor that goes from (c0, s0) to (c1, s1) while t goes from t0 by dt a symbol. The straight line between two
// phasors is shorter than 1 in the middle: the factor 1 + t (1 - t) d^2 / 2 (d: their distance) makes up for it.
DECT2_SIMD_BODY void turnBack(float* x, int cnt, float t0, float dt, float c0, float s0, float c1, float s1) {
    const float dc = c1 - c0, ds = s1 - s0, q = 0.5f * (dc * dc + ds * ds);
    V4 t = {t0, t0 + dt, t0 + 2 * dt, t0 + 3 * dt};
    const V4 t4 = all4(4 * dt);
    float rest[8];
    for (int k = 0; k < cnt; k += 4, t += t4) {
        const int m = cnt - k;
        float* p = x + 2 * k;
        if (m < 4) { std::memset(rest, 0, sizeof rest); std::memcpy(rest, p, sizeof(float) * 2 * (size_t)m); p = rest; }
        V4 xr, xi;
        load4(p, xr, xi);
        const V4 f = 1.f + t * (1.f - t) * q, c = (c0 + t * dc) * f, s = (s0 + t * ds) * f;
        store4(p, xr * c + xi * s, xi * c - xr * s);
        if (m < 4) std::memcpy(x + 2 * k, rest, sizeof(float) * 2 * (size_t)m);
    }
}

// true when the points are the plain 8PSK: a point at every multiple of 45 degrees (some S2X modes of 8 points have two rings)
bool plain8psk(const cf32* c) {
    for (int i = 0; i < 8; i++) {
        const float a = std::fabs(c[i].real()), b = std::fabs(c[i].imag()), u = std::max(a, b), v = std::min(a, b);
        if (std::fabs(u * u + v * v - 1.f) > 1e-4f || (v > 1e-4f && u - v > 1e-4f)) return false;
    }
    return true;
}
} // namespace

void s2RefinePhase(cf32* sym, int n, int mod, int rate, float sigma2, int W, int iterations) {
    if (n < 4 * W || W < 4) return;
    float* const x = reinterpret_cast<float*>(sym);
    const float invS = 1.f / std::max(sigma2, 1e-4f);
    const bool psk8 = mod == k8psk && plain8psk(s2Constellation(mod, rate));
    const NearestPoint* np = mod == kQpsk || psk8 ? nullptr : &nearestPoint(mod, rate);
    const int nb = n / W;
    std::vector<float> work((size_t)nb * 4);
    float *const sr = work.data(), *const si = sr + nb, *const c = si + nb, *const s = c + nb;
    const float dt = 1.f / (float)W;
    const int up = (W + 1) / 2;                         // the first symbol at or after the centre of a block
    const float t0 = ((float)up - 0.5f * (float)W) * dt;
    for (int it = 0; it < iterations; it++) {
        if (mod == kQpsk) blockSums(x, n, W, nb, QpskSoft(invS), sr, si);
        else if (psk8) blockSums(x, n, W, nb, Psk8Soft(invS), sr, si);
        else blockSums(x, n, W, nb, PairSoft(*np, invS), sr, si);
        // zero lag smoothing across the blocks: a 1 2 1 weighted vector sum (the weights are the block magnitudes, so unreliable blocks count little)
        bool tiny = true;
        for (int b = 0; b < nb; b++) {
            const int l = b > 0 ? b - 1 : b, r = b + 1 < nb ? b + 1 : b;
            float re = 2.f * sr[b], im = 2.f * si[b];
            if (l != b) { re += sr[l]; im += si[l]; }
            if (r != b) { re += sr[r]; im += si[r]; }
            const float e = re * re + im * im;
            if (e > 1e-18f) { const float g = 1.f / std::sqrt(e); c[b] = re * g; s[b] = im * g; }
            else { c[b] = b ? c[b - 1] : 1.f; s[b] = b ? s[b - 1] : 0.f; }
            tiny = tiny && c[b] > 0.f && std::fabs(s[b]) < 0.02f;
        }
        // the correction runs from block centre to block centre, and stays the same before the first and after the last one
        turnBack(x, up, 0.f, 0.f, c[0], s[0], c[0], s[0]);
        for (int b = 0; b + 1 < nb; b++) turnBack(x + 2 * ((size_t)b * (size_t)W + (size_t)up), W, t0, dt, c[b], s[b], c[b + 1], s[b + 1]);
        const int last = (nb - 1) * W + up;
        turnBack(x + 2 * (size_t)last, n - last, 0.f, 0.f, c[nb - 1], s[nb - 1], c[nb - 1], s[nb - 1]);
        if (tiny) break;       // the decisions of a second pass would be the same ones
    }
}

} // namespace dvbs
} // namespace dect2
