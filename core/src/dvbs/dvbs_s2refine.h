// DVB-S2 receiver: decisions and phase refinement on a whole frame of symbols. The carrier loop runs causally with a narrow bandwidth (so that it
// does not slip on noisy symbols); the frame is then handed over here, where the phase error that the loop left (phase noise of the LNB faster
// than the loop, lag) is measured in blocks against decisions on the same symbols and taken out with a zero lag smoother. Internal.
#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <vector>

namespace dect2 {
namespace dvbs {

// Nearest constellation point of a symbol from a lookup grid (an approximation at the cell borders is fine for phase estimation)
class NearestPoint {
public:
    void build(const cf32* points, int count);
    // index of the nearest point
    int index(float re, float im) const {
        int ix = (int)((re + lim_) * scale_), iy = (int)((im + lim_) * scale_);
        ix = ix < 0 ? 0 : ix >= grid_ ? grid_ - 1 : ix;
        iy = iy < 0 ? 0 : iy >= grid_ ? grid_ - 1 : iy;
        return idx_[(size_t)iy * (size_t)grid_ + (size_t)ix];
    }
    // indices of the nearest and of the second nearest point (the soft detector of a dense constellation only needs those two)
    void index2(float re, float im, int& i1, int& i2) const {
        int ix = (int)((re + lim_) * scale_), iy = (int)((im + lim_) * scale_);
        ix = ix < 0 ? 0 : ix >= grid_ ? grid_ - 1 : ix;
        iy = iy < 0 ? 0 : iy >= grid_ ? grid_ - 1 : iy;
        i1 = idx_[(size_t)iy * (size_t)grid_ + (size_t)ix];
        i2 = idx2_[(size_t)iy * (size_t)grid_ + (size_t)ix];
    }
    // the same two points as 4 floats: their middle (re, im) and half the way from the second to the nearest one (re, im)
    const float* pair(float re, float im) const {
        int ix = (int)((re + lim_) * scale_), iy = (int)((im + lim_) * scale_);
        ix = ix < 0 ? 0 : ix >= grid_ ? grid_ - 1 : ix;
        iy = iy < 0 ? 0 : iy >= grid_ ? grid_ - 1 : iy;
        return &pairs_[4 * (size_t)pairIdx_[(size_t)iy * (size_t)grid_ + (size_t)ix]];
    }
    // index() of `n` symbols times `gain`, as bytes
    void indexN(const cf32* x, int n, float gain, uint8_t* out) const;
    // how far from the true border between two points the grid may decide
    float slack() const { return 0.70711f / scale_; }
    const cf32* points() const { return pts_; }
    int count() const { return n_; }
private:
    int grid_ = 128;                 // cells a side: finer for the dense S2X constellations
    float lim_ = 2.f, scale_ = 1.f;
    const cf32* pts_ = nullptr;
    int n_ = 0;
    std::vector<uint8_t> idx_, idx2_;
    std::vector<uint16_t> pairIdx_;
    std::vector<float> pairs_;
};
// The lookup grid for a constellation (built once, shared)
const NearestPoint& nearestPoint(int mod, int rate);

// Measures and removes the phase error left in `x` (the data symbols of one frame, after the carrier loop). `sigma2` is the noise variance per real
// dimension; `blockSyms` the length of a block.
void s2RefinePhase(cf32* x, int n, int mod, int rate, float sigma2, int blockSyms, int iterations = 2);

} // namespace dvbs
} // namespace dect2
