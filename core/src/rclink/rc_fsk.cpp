// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Burst finder and FSK slicer of the hopping links; see rc_fsk.h.
#include "dect2/rclink/rc_fsk.h"
#include "burst_vec.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>

namespace dect2 {
namespace rclink {

void BurstFinder::configure(double rate, double thresholdDb, double maxSec) {
    fs_ = rate;
    thr_ = std::pow(10.0, thresholdDb / 10.0);
    maxSec_ = maxSec;
    int n = 64;
    while (n < 2048 && rate / n > 40e3) n <<= 1;
    N_ = n;
    hop_ = n / 2;
    if (!plan_) plan_ = std::make_shared<burstvec::Plan>();
    plan_->make(n);
    rows_.assign((size_t)n * burstvec::kFrames, 0.f);
    floor_.assign(n, 0.f);
    reset();
}

void BurstFinder::reset() {
    frames_ = 0;
    base_ = 0;
    next_ = 0;
    hist_.clear();
    open_.clear();
    floorSet_ = false;
}

void BurstFinder::close(const Open& o, const std::function<void(const Burst&)>& cb) {
    if (o.frames < 2) return;                                     // one lit frame is noise or a splatter
    Burst b;
    const int64_t pre = (int64_t)N_, post = (int64_t)N_;
    b.start = std::max<int64_t>(base_, o.startFrame * hop_ - pre);
    b.end = std::min<int64_t>(end(), (o.lastFrame + 1) * (int64_t)hop_ + N_ + post);
    const double binHz = fs_ / N_;
    b.freqHz = (o.e > 0 ? o.ef / o.e : (o.lo + o.hi) * 0.5) * binHz;
    b.bwHz = o.width / o.frames * binHz;                           // the mean over its frames: the switch-on splatter must not count
    b.snrDb = (float)(10.0 * std::log10(std::max(1e-3, o.peak)));
    if (b.end > b.start) cb(b);
}

// Eight frames at a time, the first at w: their spectra are computed side by side, then looked at one after the other
void BurstFinder::frames(const cf32* w, int count, const std::function<void(const Burst&)>& cb) {
    burstvec::Plan& p = *plan_;
    burstvec::spectra(reinterpret_cast<const float*>(w), hop_, N_, p.win.data(), p.tw.data(), p.pos.data(), p.work.data(), p.pw.data(), rows_.data());
    for (int k = 0; k < count; k++) frame(rows_.data() + (size_t)k * (size_t)N_, cb);
}

void BurstFinder::frame(const float* smooth_, const std::function<void(const Burst&)>& cb) {
    if (!floorSet_) {
        floor_.assign(smooth_, smooth_ + N_);
        if (frames_ == 0) {
            // the first frame may hold a signal: start from the median of the spectrum for every bin
            std::vector<float> s = floor_;
            std::nth_element(s.begin(), s.begin() + N_ / 2, s.end());
            std::fill(floor_.begin(), floor_.end(), s[N_ / 2]);
        }
        floorSet_ = true;
    }
    std::vector<std::array<int, 2>>& segs = segs_;
    segs.clear();
    if (burstvec::anyLit(smooth_, floor_.data(), (float)thr_, N_)) for (int i = 0; i < N_;) {
        if (smooth_[i] > (float)thr_ * floor_[i]) {
            int j = i;
            while (j + 1 < N_ && (smooth_[j + 1] > (float)thr_ * floor_[j + 1] || (j + 2 < N_ && smooth_[j + 2] > (float)thr_ * floor_[j + 2]))) j++;
            segs.push_back({i, j});
            i = j + 2;
        } else i++;
    }
    burstvec::follow(smooth_, floor_.data(), (float)thr_, N_);
    for (const auto& s : segs) {
        const int lo = s[0], hi = s[1];
        double e = 0, ef = 0, pk = 0;
        for (int k = lo; k <= hi; k++) {
            e += smooth_[k];
            ef += smooth_[k] * (k - N_ / 2);
            pk = std::max(pk, (double)(smooth_[k] / floor_[k]));
        }
        Open* o = nullptr;
        for (Open& c : open_) if (lo <= c.hi + 1 && hi >= c.lo - 1) { o = &c; break; }
        if (o) {
            o->lo = lo; o->hi = hi;
            o->lastFrame = (int)frames_; o->e += e; o->ef += ef; o->peak = std::max(o->peak, pk);
            o->frames++; o->width += hi - lo + 1;
        } else open_.push_back({lo, hi, (int)frames_, frames_, e, ef, pk, 1, (double)(hi - lo + 1)});
    }
    const int maxFrames = (int)(maxSec_ * fs_ / hop_);
    for (size_t i = 0; i < open_.size();) {
        Open& o = open_[i];
        if ((int)frames_ - o.lastFrame > 2 || (int)frames_ - (int)o.startFrame > maxFrames) {
            close(o, cb);
            open_.erase(open_.begin() + (std::ptrdiff_t)i);
        } else i++;
    }
    frames_++;
}

void BurstFinder::feed(const cf32* x, size_t n, const std::function<void(const Burst&)>& cb) {
    if (fs_ <= 0) return;
    hist_.insert(hist_.end(), x, x + n);
    constexpr int K = burstvec::kFrames;
    while (next_ + (K - 1) * hop_ + N_ <= end()) {
        frames(at(next_), K, cb);
        next_ += K * hop_;
    }
    int64_t keep = next_ - N_ * 3;
    for (const Open& o : open_) keep = std::min<int64_t>(keep, o.startFrame * hop_ - 2 * N_);
    keep = std::max(keep - back_, base_);
    const size_t drop = (size_t)(keep - base_);
    if (drop > (1u << 18)) {
        hist_.erase(hist_.begin(), hist_.begin() + (std::ptrdiff_t)drop);
        base_ += (int64_t)drop;
    }
}

void BurstFinder::flush(const std::function<void(const Burst&)>& cb) {
    if (fs_ > 0 && next_ + N_ <= end()) {                          // the frames that did not make up eight
        const int count = (int)((end() - next_ - N_) / hop_) + 1;
        std::vector<cf32> w(at(next_), at(next_) + (count - 1) * hop_ + N_);
        w.resize((size_t)((burstvec::kFrames - 1) * hop_ + N_));
        frames(w.data(), count, cb);
        next_ += count * hop_;
    }
    for (const Open& o : open_) close(o, cb);
    open_.clear();
}

std::vector<float> discriminate(const BurstFinder& f, const Burst& b, double cutoffHz, double outRate, double* actualRate) {
    const double fs = f.rate();
    const int64_t n = b.end - b.start;
    std::vector<float> out;
    if (n <= 0) return out;
    int D = std::max(1, (int)std::floor(fs / outRate));
    const int taps = std::max(15, (int)(4 * fs / cutoffHz)) | 1;
    std::vector<float> h(taps);
    const int M = taps / 2;
    double sum = 0;
    for (int i = -M; i <= M; i++) {
        const double x = 2.0 * cutoffHz / fs * i;
        const double s = i == 0 ? 1.0 : std::sin(M_PI * x) / (M_PI * x);
        const double wn = 0.54 + 0.46 * std::cos(M_PI * i / (double)M);
        h[i + M] = (float)(s * wn);
        sum += s * wn;
    }
    for (float& v : h) v = (float)(v / sum);
    const cf32* x = f.at(b.start);
    // mixed in blocks: one table of the phase within a block, turned by the phase at the start of each
    constexpr int kB = 1024;
    const double inc = -2.0 * M_PI * b.freqHz / fs;
    std::vector<float> tc((size_t)kB), ts((size_t)kB), re((size_t)n), im((size_t)n);
    for (int i = 0; i < kB; i++) { tc[(size_t)i] = (float)std::cos(inc * i); ts[(size_t)i] = (float)std::sin(inc * i); }
    for (int64_t i = 0; i < n; i += kB) {
        const double ph = std::remainder(inc * (double)i, 2.0 * M_PI);
        gfskvec::mix(reinterpret_cast<const float*>(x + i), tc.data(), ts.data(), (float)std::cos(ph), (float)std::sin(ph), &re[(size_t)i], &im[(size_t)i], (int)std::min<int64_t>(kB, n - i));
    }
    if (actualRate) *actualRate = fs / D;
    const int m = n >= taps ? (int)((n - taps) / D) + 1 : 0;
    if (m < 2) return out;
    constexpr int kRoom = 16;                                      // steps() writes whole vectors
    std::vector<float> yr((size_t)(m + kRoom)), yi((size_t)(m + kRoom));
    std::vector<int32_t> idx((size_t)m);
    for (int i = 0; i < m; i++) idx[(size_t)i] = i * D;
    gfskvec::firAt(re.data(), im.data(), h.data(), taps, idx.data(), yr.data(), yi.data(), m);
    out.resize((size_t)(m + kRoom));
    burstvec::steps(yr.data(), yi.data(), out.data(), m - 1);
    out.resize((size_t)(m - 1));
    return out;
}

SyncHit findSync(const std::vector<float>& d, double sps, const std::vector<uint8_t>& pat, int maxErrors, bool invertedOk) {
    SyncHit best;
    const size_t L = pat.size();
    if (L == 0 || d.size() < (size_t)(L * sps) + 2) return best;
    // running sum for a boxcar of one symbol
    std::vector<double> run(d.size() + 1, 0.0);
    for (size_t i = 0; i < d.size(); i++) run[i + 1] = run[i] + d[i];
    const int w = std::max(1, (int)std::lround(sps));
    const int stepPts = std::max(1, (int)(sps / 8));
    const int64_t last = (int64_t)d.size() - (int64_t)((L + 2) * sps) - w;
    // where each symbol of the pattern starts after the trial position (a whole number of samples): the same for every position, and the last
    // position leaves room for all of them
    std::vector<size_t> at(L);
    for (size_t i = 0; i < L; i++) at[i] = (size_t)std::lround((double)i * sps);
    double bestScore = -1;
    std::vector<double> vals(L);
    for (int64_t p = 0; p <= last; p += stepPts) {
        double one = 0, zero = 0; int n1 = 0, n0 = 0;
        for (size_t i = 0; i < L; i++) {
            const double* r = &run[(size_t)p + at[i]];
            vals[i] = (r[w] - r[0]) / w;                           // mean over one symbol
            if (pat[i]) { one += vals[i]; n1++; } else { zero += vals[i]; n0++; }
        }
        if (!n1 || !n0) continue;
        const double m1 = one / n1, m0 = zero / n0, mid = 0.5 * (m1 + m0);
        const double sep = m1 - m0;
        if (std::fabs(sep) < 1e-6) continue;
        const bool inv = sep < 0;
        if (inv && !invertedOk) continue;
        int err = 0;
        for (size_t i = 0; i < L; i++) if (((vals[i] - mid) > 0) != ((pat[i] != 0) != inv)) err++;
        const double score = std::fabs(sep) * (double)(L - err);
        if (err <= maxErrors && score > bestScore) {
            bestScore = score;
            best.found = true;
            best.errors = err;
            best.position = (double)p + L * sps;
            best.offset = mid;
        }
    }
    return best;
}

std::vector<uint8_t> sliceBytes(const std::vector<float>& d, double sps, const SyncHit& hit, size_t nBytes, bool msbFirst) {
    std::vector<uint8_t> out;
    const int w = std::max(1, (int)std::lround(sps));
    double pos = hit.position;
    for (size_t b = 0; b < nBytes; b++) {
        uint8_t v = 0;
        bool complete = true;
        for (int i = 0; i < 8; i++) {
            int64_t a = (int64_t)std::lround(pos);
            if (a < 0 || (size_t)(a + w) > d.size()) { complete = false; break; }
            double s = 0;
            for (int k = 0; k < w; k++) s += d[(size_t)(a + k)];
            const int bit = (s / w - hit.offset) > 0;
            if (msbFirst) v = (uint8_t)((v << 1) | bit);
            else v = (uint8_t)(v | (bit << i));
            pos += sps;
        }
        if (!complete) break;
        out.push_back(v);
    }
    return out;
}

std::vector<uint8_t> bitsOfBytes(const std::vector<uint8_t>& bytes, bool msbFirst) {
    std::vector<uint8_t> out;
    for (uint8_t v : bytes)
        for (int i = 0; i < 8; i++) out.push_back(msbFirst ? (uint8_t)((v >> (7 - i)) & 1) : (uint8_t)((v >> i) & 1));
    return out;
}

} // namespace rclink
} // namespace dect2
