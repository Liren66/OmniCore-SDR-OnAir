// DVB-S/S2 receiver: spectrum analysis, see dvbs_spec.h.
#include "dvbs_spec.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <cstring>

namespace dect2 {
namespace dvbs {

namespace {
DECT2_SIMD_BODY void windowSplitBody(const float* x, const float* w, float* re, float* im, int n) {
    for (int j = 0; j < n; j++) { re[j] = x[2 * j] * w[j]; im[j] = x[2 * j + 1] * w[j]; }
}
DECT2_AVX2_DISPATCH(void, windowSplit, (const float* x, const float* w, float* re, float* im, int n), (x, w, re, im, n))
DECT2_SIMD_BODY void addPowerBody(const float* re, const float* im, double* acc, double scale, int n) {
    for (int j = 0; j < n; j++) acc[j] += ((double)re[j] * re[j] + (double)im[j] * im[j]) * scale;
}
DECT2_AVX2_DISPATCH(void, addPower, (const float* re, const float* im, double* acc, double scale, int n), (re, im, acc, scale, n))
} // namespace

void SpectrumEstimator::configure(double fs, int fftSize) {
    fs_ = fs;
    n_ = fftSize;
    log2n_ = 0;
    while ((1 << log2n_) < n_) log2n_++;
    n_ = 1 << log2n_;
    win_.resize(n_);
    hannWindowNorm(win_.data(), n_);
    re_.resize(n_); im_.resize(n_);
    refSegs_ = 0;
    reset();
}

void SpectrumEstimator::reset() {
    acc_.assign(n_, 0.0);
    part_.clear();
    segs_ = 0;
    skip_ = 0;
}

// Impulses (switches, motors, radars) are taken out of a segment: 20 us in 10 ms, 40 dB above a carrier, are 13 dB more power than the carrier has, spread
// over the whole input, and hid it. They are what stands far above the usual power of the segment for less than an eighth of it: a carrier that comes up stays.
const cf32* SpectrumEstimator::withoutImpulses(const cf32* seg) {
    constexpr int kPieces = 64;
    const int len = n_ / kPieces;
    if (len < 16) return seg;
    float pw[kPieces], sorted[kPieces];
    for (int q = 0; q < kPieces; q++) {
        const float* v = reinterpret_cast<const float*>(seg + q * len);
        float s[8] = {};
        for (int i = 0; i + 8 <= 2 * len; i += 8) for (int k = 0; k < 8; k++) s[k] += v[i + k] * v[i + k];
        pw[q] = sorted[q] = (s[0] + s[1] + s[2] + s[3] + s[4] + s[5] + s[6] + s[7]) / (float)len;
    }
    std::nth_element(sorted, sorted + kPieces / 2, sorted + kPieces);
    const float usual = sorted[kPieces / 2];
    int loud = 0;
    for (float v : pw) loud += v > 4.f * usual;
    if (loud == 0 || loud > kPieces / 8 || !(usual > 0.f)) return seg;
    if (seg != part_.data()) part_.assign(seg, seg + n_);
    for (int q = 0; q < kPieces; q++) {
        if (!(pw[q] > 4.f * usual)) continue;
        for (int i = q * len; i < (q + 1) * len; i++) if (std::norm(part_[(size_t)i]) > 16.f * usual) part_[(size_t)i] = cf32(0.f, 0.f);
    }
    return part_.data();
}

void SpectrumEstimator::push(const cf32* x, size_t n) {
    size_t i = 0;
    while (i < n) {
        if (skip_) { const size_t k = std::min(skip_, n - i); skip_ -= k; i += k; continue; }
        const size_t k = std::min<size_t>((size_t)n_ - part_.size(), n - i);
        const cf32* seg = x + i;                      // a segment that lies in the input whole is taken from there
        if (k < (size_t)n_) { part_.insert(part_.end(), x + i, x + i + k); seg = part_.data(); }
        i += k;
        if (k == (size_t)n_ || (int)part_.size() == n_) {
            seg = withoutImpulses(seg);
            windowSplit(reinterpret_cast<const float*>(seg), win_.data(), re_.data(), im_.data(), n_);
            fftSplit(re_.data(), im_.data(), log2n_, false);
            const int h = n_ / 2;                     // fft shift: bin k of the sum holds frequency (k - N/2)
            addPower(re_.data(), im_.data(), acc_.data() + h, 1.0 / n_, h);
            addPower(re_.data() + h, im_.data() + h, acc_.data(), 1.0 / n_, h);
            segs_++;
            part_.clear();
            if (stride_ > (size_t)n_) skip_ = stride_ - (size_t)n_;
        }
    }
}

std::vector<double> SpectrumEstimator::averaged() const {
    std::vector<double> p(acc_);
    if (segs_ > 0) for (auto& v : p) v /= segs_;
    return p;
}

SpectrumResult SpectrumEstimator::analyse(std::vector<SpectrumResult>* all) const { return analysePsd(averaged(), fs_, std::max(1, segs_), choice_, all); }
std::vector<SpectrumResult> SpectrumEstimator::analyseAll(int maxCarriers) const { return analyseAllPsd(averaged(), fs_, std::max(1, segs_), maxCarriers); }

void SpectrumEstimator::setReference(std::vector<double> psd, int segments) {
    ref_ = std::move(psd);
    refSegs_ = (int)ref_.size() == n_ ? segments : 0;
    start_ = ref_; startSegs_ = refSegs_;
}

namespace {
double medianOf(std::vector<double> v) {
    std::nth_element(v.begin(), v.begin() + (std::ptrdiff_t)(v.size() / 2), v.end());
    return v[v.size() / 2];
}
}

// 1 where nothing changed, whatever the gain does
std::vector<double> SpectrumEstimator::overReference() const {
    std::vector<double> p = averaged();
    for (int k = 0; k < n_; k++) p[(size_t)k] /= std::max(1e-30, ref_[(size_t)k]);
    const double m = 1.0 / std::max(1e-30, medianOf(p));
    for (double& v : p) v *= m;
    return p;
}

SpectrumResult SpectrumEstimator::analyseChange() const {
    const int s = std::max(1, segs_);
    const SpectrumResult r = analysePsd(overReference(), fs_, std::max(1, (int)((double)s * refSegs_ / (s + refSegs_))), choice_);   // both spectra are noisy
    if (!r.valid || !choice_.on || choice_.at(r.centerHz, r.rateHz, fs_)) return r;
    // A carrier beside the chosen place has to be the only one, and the change shows only what is new
    const SpectrumResult whole = analyse();
    return whole.valid && std::fabs(whole.centerHz - r.centerHz) < 0.25 * r.rateHz ? r : SpectrumResult();
}

std::pair<int, int> SpectrumEstimator::bins(double loHz, double hiHz) const {
    return {std::max(0, (int)(loHz / fs_ * n_ + n_ / 2)), std::min(n_ - 1, (int)(hiHz / fs_ * n_ + n_ / 2))};
}

namespace {
constexpr double kRiseDb = 0.7;
}

// Medians: a steady carrier that comes up is no rise, nor is a neighbour. Outside the band stands for the gain of the radio; a carrier that fills the
// input leaves nothing there, and its level counts as it is.
double SpectrumEstimator::bandChange(double loHz, double hiHz) const {
    const auto [a, b] = bins(loHz, hiHz);
    std::vector<double> in, out;
    for (int k = 0; k < n_; k++) (k >= a && k <= b ? in : out).push_back(acc_[(size_t)k] / segs_ / std::max(1e-30, start_[(size_t)k]));
    if (in.empty()) return 1;
    return medianOf(std::move(in)) / (out.size() * 20 < (size_t)n_ ? 1.0 : std::max(1e-30, medianOf(std::move(out))));
}

bool SpectrumEstimator::risen(double loHz, double hiHz) const {
    if (startSegs_ <= 0 || segs_ <= 0) return false;
    const auto [a, b] = bins(loHz, hiHz);
    const double sd = 1.25 * std::sqrt((1.0 / segs_ + 1.0 / startSegs_) / std::max(1, b - a + 1));     // of a median over the band
    return bandChange(loHz, hiHz) > std::max(std::pow(10.0, kRiseDb / 10), 1 + 5 * sd);
}

void SpectrumEstimator::updateReference(double loHz, double hiHz) {
    const std::vector<double> d = overReference();
    const auto [a, b] = bins(loHz, hiHz);
    double m = 0;
    for (int k = a; k <= b; k++) m += d[(size_t)k];
    if (b > a && m / (b - a + 1) < 0.94) { setReference(averaged(), segs_); return; }
    const double w = (double)segs_ / (segs_ + refSegs_);
    for (int k = 0; k < n_; k++) ref_[(size_t)k] *= 1 - w + w * d[(size_t)k];
    refSegs_ = std::min(refSegs_ + segs_, 480);
}

void SpectrumEstimator::display(std::vector<float>& db, int points) const {
    const std::vector<double> p = averaged();
    db.assign(points, -200.f);
    double mx = 1e-30;
    for (double v : p) mx = std::max(mx, v);
    const int per = std::max(1, n_ / points);
    for (int i = 0; i < points; i++) {
        double s = 0; int c = 0;
        for (int k = i * n_ / points; k < std::min(n_, i * n_ / points + per); k++) { s += p[k]; c++; }
        db[i] = (float)(10 * std::log10(std::max(1e-30, c ? s / c : 0.0) / mx));
    }
}

namespace {
inline double binHzOf(double fs, int n) { return fs / n; }
// moving average with half width w (edges use what is there)
std::vector<double> boxcar(const std::vector<double>& x, int w) {
    const int n = (int)x.size();
    std::vector<double> y(n), cs(n + 1, 0.0);
    for (int i = 0; i < n; i++) cs[i + 1] = cs[i] + x[i];
    for (int i = 0; i < n; i++) { const int a = std::max(0, i - w), b = std::min(n - 1, i + w); y[i] = (cs[b + 1] - cs[a]) / (b - a + 1); }
    return y;
}
DECT2_SIMD_BODY void medianRowBody(const double* x, double* y, int n) {
    const auto lo = [](double a, double b) { return a < b ? a : b; };
    const auto hi = [](double a, double b) { return a < b ? b : a; };
    for (int i = 2; i < n - 2; i++) {
        const double f = hi(lo(x[i - 2], x[i - 1]), lo(x[i + 1], x[i + 2])), g = lo(hi(x[i - 2], x[i - 1]), hi(x[i + 1], x[i + 2]));
        y[i] = hi(lo(f, g), lo(hi(f, g), x[i]));
    }
}
DECT2_AVX2_DISPATCH(void, medianRow, (const double* x, double* y, int n), (x, y, n))
std::vector<double> median5(const std::vector<double>& x) {
    const int n = (int)x.size();
    std::vector<double> y(x);
    medianRow(x.data(), y.data(), n);
    return y;
}
// the largest of a[k] = hi[k] - lo[k], k < n
DECT2_SIMD_BODY double topDifferenceBody(const double* hi, const double* lo, int n) {
    double m[8];
    for (double& v : m) v = -1e300;
    int k = 0;
    for (; k + 8 <= n; k += 8) for (int j = 0; j < 8; j++) { const double d = hi[k + j] - lo[k + j]; m[j] = d > m[j] ? d : m[j]; }
    for (; k < n; k++) m[0] = std::max(m[0], hi[k] - lo[k]);
    return *std::max_element(m, m + 8);
}
DECT2_AVX2_DISPATCH(double, topDifference, (const double* hi, const double* lo, int n), (hi, lo, n))
}

namespace {
// Weakest carrier the search takes, plateau over noise floor less one: -12 dB. The weakest DVB-S2X frame needs an Es/N0 of -9.9 dB (EN 302 307-2 table
// 20b). The floor is known to a few percent only, and over a large part of the band that alone is many standard deviations: noise passed for a carrier.
constexpr double kLeastExcess = 0.06;
constexpr double kMostScatter = 0.15;       // relative, of the smoothed spectrum: more is not the noise's own

// The rectangle that stands out of the floor most, in units of the scatter of an average over so many bins (z), among those of every width and position.
// cs: the sums of the spectrum up to each bin
struct WeakPeak { double z = 0; int width = 0, at = 0; };
WeakPeak weakPeak(const std::vector<double>& cs, double floorLin, int segments) {
    const int n = (int)cs.size() - 1;
    WeakPeak best;
    for (double w = 24; w < 0.92 * n; w *= 1.02) {
        const int wi = (int)w;
        const int stp = std::max(1, wi / 48), h = wi / 2, first = h + 2;
        if (first + h + 2 >= n) continue;
        const int count = (n - first - h - 3) / stp + 1;       // positions first, first + stp ...
        double top = -1e300;
        if (stp == 1) top = topDifference(&cs[(size_t)(first + h)], &cs[(size_t)(first - h)], count);
        else for (int q = 0, k0 = first; q < count; q++, k0 += stp) top = std::max(top, cs[(size_t)(k0 + h)] - cs[(size_t)(k0 - h)]);
        const double mean = top / wi;
        if (mean <= floorLin * (1 + kLeastExcess)) continue;
        const double z = (mean - floorLin) / floorLin * std::sqrt(std::max(1, segments) * wi / 2.0);
        if (z <= best.z) continue;
        best.z = z; best.width = wi;
        for (best.at = first; cs[(size_t)(best.at + h)] - cs[(size_t)(best.at - h)] != top;) best.at += stp;
    }
    return best;
}

// Relative scatter (standard deviation) of the values of x, from the median difference of two that are `lag` apart: the levels of carriers and a floor
// that slopes make a few large differences or many tiny ones. Stretches that were blanked out (all the same) do not count.
double scatterAt(const std::vector<double>& x, int lag) {
    std::vector<double> d;
    d.reserve(x.size());
    for (size_t k = (size_t)lag; k < x.size(); k++)
        if (x[k] != x[k - (size_t)lag]) d.push_back(2 * std::fabs(x[k] - x[k - (size_t)lag]) / std::max(1e-30, x[k] + x[k - (size_t)lag]));
    return d.size() < 16 ? 0.0 : medianOf(std::move(d)) / (0.6745 * 1.4142);
}

// The bins of x beside a peak and its slopes, or beside the peak alone when the slopes leave less than a thirtieth of the band
std::vector<double> beside(const std::vector<double>& x, const WeakPeak& peak) {
    const int n = (int)x.size();
    for (int half = peak.width / 2 + peak.width / 8;; half = peak.width / 2) {
        const int lo = std::max(0, peak.at - half), hi = std::min(n, peak.at + half);
        if (lo + n - hi < n / 30 && half > peak.width / 2) continue;
        std::vector<double> r(x.begin(), x.begin() + lo);
        r.insert(r.end(), x.begin() + hi, x.end());
        return r;
    }
}

// `region` (when given) receives the bins around the strongest peak, so that a caller can blank out a candidate that could not be measured (a carrier
// cut by the edge of the band)
SpectrumResult analyseOne(const std::vector<double>& psd, double fs, int segments, std::pair<int, int>* region = nullptr) {
    SpectrumResult r;
    const int n = (int)psd.size();
    if (n < 256) return r;
    std::vector<double> p(psd);
    // the DC spike of a radio: replace the bins around 0 Hz by a straight line between their neighbours
    {
        const int c = n / 2, w = 3;
        for (int k = c - w; k <= c + w; k++) p[k] = p[c - w - 1] + (p[c + w + 1] - p[c - w - 1]) * (double)(k - (c - w - 1)) / (2 * w + 2);
    }
    const std::vector<double> sm = boxcar(median5(p), 2);
    const std::vector<double> wide = boxcar(p, std::max(8, n / 128));
    // noise floor: a low percentile of the spectrum (corrected for the bias of a percentile of a noisy average)
    std::vector<double> s(sm);
    std::nth_element(s.begin(), s.begin() + (std::ptrdiff_t)(n * 0.15), s.end());
    const double low = s[(size_t)(n * 0.15)];
    double floorLin = low / (1.0 - 1.04 / std::sqrt(4.0 * std::max(1, segments)));
    // the carrier: the strongest region of the wide average
    int kpk = n / 2;
    for (int k = 4; k < n - 4; k++) if (wide[k] > wide[kpk]) kpk = k;
    // the plateau level: the mean of the spectrum around the peak
    double lp = wide[kpk];
    if (region) {
        const double lvl = floorLin + 0.4 * (lp - floorLin);
        int a = kpk, b = kpk;
        while (a > 0 && wide[a - 1] > lvl) a--;
        while (b < n - 1 && wide[b + 1] > lvl) b++;
        *region = {a, b};
    }
    double lo = -1, hi = -1;
    bool templ = false;
    if (lp < 4.0 * floorLin) {
        // a weak carrier: no clean edges to see. Try rectangles of every width and position: the average inside, compared with the noise floor,
        // in units of the scatter of an average over that many bins
        std::vector<double> cs(n + 1, 0.0);
        for (int i = 0; i < n; i++) cs[i + 1] = cs[i] + p[i];
        WeakPeak best = weakPeak(cs, floorLin, segments);
        // That is for noise as even as an average over so many segments is. The noise of a radio has ripple beside it, and so has any noise that repeats: the
        // low percentile then lies further under the floor, and a stretch a little over that passed for a carrier, whose hunt takes ten times what the search
        // does. The scatter is measured, on scales well below the width found, and what is found again with the floor and the scatter as they are is a carrier.
        // Measured beside the candidate, not in it: an echo ripples the carrier, and its floor would go up with that.
        for (int round = 0; round < 3 && best.z >= 8.0; round++) {
            const double rel = 1.0 / std::sqrt(4.0 * std::max(1, segments));
            const double seen = std::min(kMostScatter, scatterAt(beside(sm, best), std::max(8, std::min(best.width / 4, n / 256))));
            const double truer = seen > 1.25 * rel ? low / (1.0 - 1.04 * seen) : floorLin;
            if (truer > 1.005 * floorLin) { floorLin = truer; best = weakPeak(cs, floorLin, segments); continue; }
            const std::vector<double> rest = beside(p, best);
            double worse = 1;
            for (int div = 2; div <= 8; div *= 2) {
                const int part = std::max(8, std::min({best.width / div, n / 64, (int)rest.size() / 32}));
                std::vector<double> means(rest.size() / (size_t)part);
                for (size_t i = 0; i < means.size(); i++) means[i] = std::accumulate(rest.begin() + (std::ptrdiff_t)(i * (size_t)part), rest.begin() + (std::ptrdiff_t)((i + 1) * (size_t)part), 0.0) / part;
                worse = std::max(worse, scatterAt(means, 1) * std::sqrt(std::max(1, segments) * part / 2.0));
            }
            if (worse > 1.5) best.z /= worse;
            break;
        }
        const double bestZ = best.z;
        const int bw = best.width, bk = best.at;
        r.zscore = (float)bestZ;
        if (bestZ < 8.0 || bw < 24) return r;
        lo = bk - bw / 2.0; hi = bk + bw / 2.0;
        lp = (cs[bk + bw / 2] - cs[bk - bw / 2]) / bw;
        kpk = bk;
        templ = true;
    }
    if (!templ) r.zscore = 100.f;
    r.floorDb = (float)(10 * std::log10(std::max(1e-30, floorLin)));
    r.plateauDb = (float)(10 * std::log10(std::max(1e-30, lp)));
    r.snrDb = r.plateauDb - r.floorDb;
    if (!templ && lp < 2.0 * floorLin) return r;
    double half = floorLin + 0.5 * (lp - floorLin);
    // crossing of the half level: the first bin outward that is below and stays below for the next eight bins
    auto cross = [&](int dir) -> double {
        const int run = 8;
        for (int i = kpk; i > run && i < n - run - 1; i += dir) {
            if (sm[i] >= half) continue;
            bool stays = true;
            for (int j = 1; j <= run && stays; j++) stays = sm[i + dir * j] < half * 1.05;
            if (!stays) continue;
            const double a = sm[i - dir], b = sm[i];             // a >= half > b (or close to it)
            const double f = a > b ? (a - half) / (a - b) : 0.5;
            return (double)(i - dir) + dir * f;
        }
        return -1;
    };
    if (!templ) {
        lo = cross(-1); hi = cross(+1);
        if (lo < 0 || hi < 0 || hi - lo < 6) return r;
    }
    // the peak of a noisy spectrum is too high; the plateau is the mean over the middle of the region, and the edges follow from that level
    for (int it = 0; it < (templ ? 0 : 3); it++) {
        const int a = (int)(lo + 0.3 * (hi - lo)), b = (int)(lo + 0.7 * (hi - lo));
        double m = 0; int c = 0;
        for (int k = a; k <= b; k++) { m += p[k]; c++; }
        lp = m / std::max(1, c);
        half = floorLin + 0.5 * (lp - floorLin);
        const double l2 = cross(-1), h2 = cross(+1);
        if (l2 < 0 || h2 < 0 || h2 - l2 < 6) break;
        lo = l2; hi = h2;
    }
    r.plateauDb = (float)(10 * std::log10(std::max(1e-30, lp)));
    r.snrDb = r.plateauDb - r.floorDb;
    const double binHz = fs / n;
    r.edgeLoHz = (lo - n / 2) * binHz;
    r.edgeHiHz = (hi - n / 2) * binHz;
    r.rateHz = r.edgeHiHz - r.edgeLoHz;
    r.centerHz = 0.5 * (r.edgeHiHz + r.edgeLoHz);
    r.levelDb = (float)(10 * std::log10(std::max(1e-30, lp - floorLin)));
    {   // least squares fit of a raised cosine spectrum to all bins around the carrier: centre, rate, level, floor (and the roll-off when the signal is strong)
        double th[5] = {r.centerHz / binHzOf(fs, n), r.rateHz / binHzOf(fs, n), lp, floorLin, 0.35};   // centre and rate in bins
        const bool fitAlpha = lp > 15.0 * floorLin;
        const int np = fitAlpha ? 5 : 4;
        const int a = std::max(3, (int)(th[0] + n / 2 - 0.62 * th[1])), b = std::min(n - 4, (int)(th[0] + n / 2 + 0.62 * th[1]));
        auto model = [&](const double* t, int k) {
            const double x = std::fabs((double)(k - n / 2) - t[0]) / t[1];
            const double al = std::max(0.03, std::min(0.6, t[4]));
            double m;
            if (x <= 0.5 * (1 - al)) m = 1;
            else if (x >= 0.5 * (1 + al)) m = 0;
            else { const double c = std::cos(3.14159265358979 / (2 * al) * (x - 0.5 * (1 - al))); m = c * c; }
            return t[3] + t[2] * m;
        };
        std::vector<double> wgt(n, 0.0);
        for (int k = a; k <= b; k++) { const double mv = model(th, k); wgt[k] = 1.0 / (mv * mv); }
        auto cost = [&](const double* t) { double c = 0; for (int k = a; k <= b; k++) { const double d = p[k] - model(t, k); c += wgt[k] * d * d; } return c; };
        std::vector<double> base((size_t)(b - a + 1));       // the model at th
        const auto rebase = [&] { for (int k = a; k <= b; k++) base[(size_t)(k - a)] = model(th, k); };
        rebase();
        double lambda = 1e-2, cur = cost(th);
        const double c0 = cur;
        for (int it = 0; it < 25; it++) {
            double J[5][1] = {}, A[5][5] = {}, g[5] = {};
            (void)J;
            const double step[5] = {0.5, 0.002 * th[1], 0.01 * th[2], 0.01 * th[3], 0.01};
            std::vector<std::vector<double>> jac(np, std::vector<double>(b - a + 1));
            for (int q = 0; q < np; q++) {
                double t2[5]; memcpy(t2, th, sizeof t2); t2[q] += step[q];
                for (int k = a; k <= b; k++) jac[q][k - a] = (model(t2, k) - base[(size_t)(k - a)]) / step[q];
            }
            for (int k = a; k <= b; k++) {
                const double res = p[k] - base[(size_t)(k - a)], w = wgt[k];
                for (int i = 0; i < np; i++) { g[i] += w * jac[i][k - a] * res; for (int j = 0; j < np; j++) A[i][j] += w * jac[i][k - a] * jac[j][k - a]; }
            }
            // solve (A + lambda diag(A)) d = g by Gaussian elimination
            double M[5][6];
            for (int i = 0; i < np; i++) { for (int j = 0; j < np; j++) M[i][j] = A[i][j] + (i == j ? lambda * A[i][i] : 0); M[i][np] = g[i]; }
            bool ok = true;
            for (int i = 0; i < np && ok; i++) {
                int piv = i;
                for (int j = i + 1; j < np; j++) if (std::fabs(M[j][i]) > std::fabs(M[piv][i])) piv = j;
                if (std::fabs(M[piv][i]) < 1e-30) { ok = false; break; }
                for (int j = 0; j <= np; j++) std::swap(M[i][j], M[piv][j]);
                for (int j = i + 1; j < np; j++) { const double f = M[j][i] / M[i][i]; for (int k = i; k <= np; k++) M[j][k] -= f * M[i][k]; }
            }
            if (!ok) break;
            double d[5] = {};
            for (int i = np - 1; i >= 0; i--) { double v = M[i][np]; for (int j = i + 1; j < np; j++) v -= M[i][j] * d[j]; d[i] = v / M[i][i]; }
            double t2[5]; memcpy(t2, th, sizeof t2);
            for (int i = 0; i < np; i++) t2[i] += d[i];
            if (t2[1] <= 4 || t2[2] <= 0 || t2[3] <= 0) { lambda *= 10; continue; }
            const double c2 = cost(t2);
            if (c2 < cur) { memcpy(th, t2, sizeof th); rebase(); cur = c2; lambda = std::max(1e-6, lambda * 0.3); if (std::fabs(d[1]) < 1e-3 * th[1] * 0.01 && std::fabs(d[0]) < 0.01) break; }
            else lambda *= 8;
        }
        // (a fit to a spectrum without a clear carrier can run away: the centre stays in the range that was fitted)
        if (cur < c0 * 1.0001 && th[1] > 8 && th[0] + n / 2 >= a && th[0] + n / 2 <= b) {
            r.rateHz = th[1] * binHzOf(fs, n);
            r.centerHz = th[0] * binHzOf(fs, n);
            r.edgeLoHz = r.centerHz - 0.5 * r.rateHz; r.edgeHiHz = r.centerHz + 0.5 * r.rateHz;
            lp = th[2]; floorLin = th[3];
            r.plateauDb = (float)(10 * std::log10(std::max(1e-30, lp)));
            r.floorDb = (float)(10 * std::log10(std::max(1e-30, floorLin)));
            r.snrDb = r.plateauDb - r.floorDb;
            if (fitAlpha) r.rollOff = std::max(0.03, std::min(0.6, th[4]));
        }
        // misfit: weighted rms of the residual over the carrier (1 = the scatter of an averaged periodogram is the only error)
        double ms = 0; int cnt = 0;
        for (int k = a; k <= b; k++) { const double mv = model(th, k); ms += (p[k] - mv) * (p[k] - mv) / (mv * mv); cnt++; }
        r.fitRms = (float)std::sqrt(ms / std::max(1, cnt));
    }
    // flatness of the plateau
    {
        const int a = (int)(lo + 0.2 * (hi - lo)), b = (int)(lo + 0.8 * (hi - lo));
        double m = 0, v = 0; int c = 0;
        for (int k = a; k <= b; k++) { m += sm[k]; c++; }
        m /= std::max(1, c);
        for (int k = a; k <= b; k++) { const double d = 10 * std::log10(std::max(1e-30, sm[k]) / std::max(1e-30, m)); v += d * d; }
        r.flatnessDb = (float)std::sqrt(v / std::max(1, c));
    }
    // roll-off from the width at -20 dB: the raised cosine reaches 1 % of the plateau at 0.5 + 0.436 alpha symbol rates from the centre
    if (lp > 150.0 * floorLin) {
        const double l20 = floorLin + 0.01 * (lp - floorLin);
        auto cross20 = [&](int dir) -> double {
            for (int i = (dir < 0 ? (int)lo : (int)hi); i > 4 && i < n - 5; i += dir) {
                if (sm[i] >= l20) continue;
                const double a = sm[i - dir], b = sm[i];
                const double f = a > b ? (a - l20) / (a - b) : 0.5;
                return (double)(i - dir) + dir * f;
            }
            return -1;
        };
        const double a20 = cross20(-1), b20 = cross20(+1);
        if (a20 > 0 && b20 > 0) {
            r.bw20Hz = (b20 - a20) * binHz;
            if (r.rollOff == 0) r.rollOff = std::max(0.0, std::min(0.5, (r.bw20Hz / r.rateHz - 1.0) / 0.872));
        }
    }
    r.valid = true;
    return r;
}
} // namespace

// Whether r is the skirt of a stronger carrier found before it (one that an echo or an overdriven radio ripples is measured too narrow, and what is left
// of it beside the blanked part looks like a carrier of its own): much narrower, and the spectrum does not dip on the way to it. Between two carriers it does:
// a short dip well under r's level, or, for a weak carrier whose level is mostly noise, a stretch half as wide as r that is nearer the noise floor than r.
static bool isSkirt(const SpectrumResult& r, const std::vector<SpectrumResult>& found, const std::vector<double>& smooth, const std::vector<double>& sums, double floorLin, double fs) {
    const int n = (int)smooth.size();
    const auto bin = [&](double hz) { return std::max(0, std::min(n - 1, (int)std::lround(hz / fs * n + n / 2.0))); };
    const auto mean = [&](int a, int count) { return (sums[(size_t)(a + count)] - sums[(size_t)a]) / count; };
    const int stretch = std::max(12, std::min(n / 2, (int)(0.5 * r.rateHz / fs * n)));
    const double own = mean(std::max(0, std::min(n - stretch, bin(r.centerHz) - stretch / 2)), stretch), halfway = 0.5 * (own + floorLin);
    for (const SpectrumResult& s : found) {
        if (s.levelDb < r.levelDb || r.rateHz > 0.5 * s.rateHz) continue;
        const int from = bin(r.centerHz), to = bin(r.centerHz < s.centerHz ? s.edgeLoHz : s.edgeHiHz), step = from < to ? 1 : -1;
        const double least = 0.7 * smooth[(size_t)from];
        bool dips = false;
        for (int k = from; k != to && !dips; k += step) dips = smooth[(size_t)k] < least;
        for (int k = std::min(from, to); k + stretch <= std::max(from, to) && !dips; k++) dips = mean(k, stretch) < halfway;
        if (!dips) return true;
    }
    return false;
}

// A transponder carries several carriers side by side: the one wanted is the one the user tuned to, the one nearest the centre among those that are not
// much weaker than the strongest. The strongest is found first, blanked out, and the search repeated.
// first, early (when given): the result for the untouched spectrum, and how many of the carriers the first four rounds gave.
constexpr int kFewRounds = 4;
static std::vector<SpectrumResult> collectCarriers(const std::vector<double>& psd, double fs, int segments, int maxCarriers, SpectrumResult* first = nullptr, size_t* early = nullptr) {
    std::vector<double> p(psd);
    std::vector<SpectrumResult> found;
    const int n = (int)p.size();
    std::vector<double> smooth, sums;          // of the untouched spectrum, for isSkirt(): made when there is a second carrier, which noise has not
    double floorLin = 0;
    const auto skirt = [&](const SpectrumResult& r) {
        if (smooth.empty()) {
            smooth = boxcar(psd, std::max(2, n / 512));
            sums.assign((size_t)n + 1, 0.0);
            for (int k = 0; k < n; k++) sums[(size_t)k + 1] = sums[(size_t)k] + psd[(size_t)k];
            std::vector<double> sorted(smooth);
            std::nth_element(sorted.begin(), sorted.begin() + n / 8, sorted.end());
            floorLin = sorted[(size_t)(n / 8)];
        }
        return isSkirt(r, found, smooth, sums, floorLin, fs);
    };
    for (int it = 0; it < maxCarriers; it++) {
        std::pair<int, int> reg{0, -1};
        const SpectrumResult r = analyseOne(p, fs, segments, &reg);
        if (it == 0 && first) *first = r;
        if (!r.valid) {
            // a candidate that cannot be measured (cut by the edge of the band, say): blank it out and look at the next one
            if (reg.second < reg.first || r.zscore < 8.f || it == maxCarriers - 1) break;
            std::vector<double> s(p);
            std::nth_element(s.begin(), s.begin() + (std::ptrdiff_t)(n * 0.15), s.end());
            const double fl = s[(size_t)(n * 0.15)];
            const int m = std::max(8, (reg.second - reg.first) / 3);
            for (int k = std::max(0, reg.first - m); k <= std::min(n - 1, reg.second + m); k++) p[(size_t)k] = fl;
            continue;
        }
        if (r.zscore < 8.f) break;
        if (found.empty() || !skirt(r)) found.push_back(r);
        if (early && it < kFewRounds) *early = found.size();
        const double bin = fs / n, w = r.edgeHiHz - r.edgeLoHz;
        const int a = std::max(0, (int)std::floor((r.edgeLoHz - 0.35 * w) / bin + n / 2.0)), b = std::min(n - 1, (int)std::ceil((r.edgeHiHz + 0.35 * w) / bin + n / 2.0));
        const double blank = std::pow(10.0, r.floorDb / 10.0);
        for (int k = a; k <= b; k++) p[(size_t)k] = blank;
    }
    return found;
}

std::vector<SpectrumResult> analyseAllPsd(const std::vector<double>& psd, double fs, int segments, int maxCarriers) {
    std::vector<SpectrumResult> v = collectCarriers(psd, fs, segments, std::max(1, std::min(maxCarriers, 32)));
    std::sort(v.begin(), v.end(), [](const SpectrumResult& a, const SpectrumResult& b) { return a.centerHz < b.centerHz; });
    return v;
}

bool CarrierChoice::at(double hz, double rateHz, double fs) const {
    // The edges are measured to a bin or two of the wide spectrum, and an offset typed by hand may be a little beside the carrier. Not more: the next
    // carrier may begin a tenth of a symbol rate further on.
    return std::fabs(hz - centerHz) <= 0.5 * rateHz + std::min(0.1 * rateHz, 0.005 * fs) + fs / 2048;
}

bool CarrierChoice::isOther(const Seen& c) const {
    return std::any_of(others.begin(), others.end(), [&](const Seen& o) {
        return std::fabs(o.centerHz - c.centerHz) < 0.25 * std::min(o.rateHz, c.rateHz) && std::fabs(std::log(o.rateHz / c.rateHz)) < 0.35;
    });
}

bool CarrierChoice::likeRate(double hz) const { return rateHz <= 0 || std::fabs(std::log(hz / rateHz)) < 0.35; }

int CarrierChoice::find(const std::vector<Seen>& list, double fs) const {
    int best = -1;
    for (size_t i = 0; i < list.size(); i++) {
        const Seen& c = list[i];
        if (!at(c.centerHz, c.rateHz, fs) || (best >= 0 && std::fabs(c.centerHz - centerHz) >= std::fabs(list[(size_t)best].centerHz - centerHz))) continue;
        if (!isOther(c)) best = (int)i;
    }
    return best;
}

int CarrierChoice::findMoved(const std::vector<Seen>& list, double fs) const {
    const int k = find(list, fs);
    if (k >= 0 || list.size() != 1) return k;
    const Seen& c = list[0];
    const double off = std::fabs(c.centerHz - centerHz);
    if (off - 0.5 * c.rateHz > 0.02 * fs || isOther(c) || !likeRate(c.rateHz)) return -1;
    // Its rate is not known: a neighbour in a row of carriers is 1.4 symbol rates away or more
    return rateHz > 0 || off <= 1.35 * c.rateHz ? 0 : -1;
}

SpectrumResult analysePsd(const std::vector<double>& psd, double fs, int segments, const CarrierChoice& choice, std::vector<SpectrumResult>* all) {
    SpectrumResult first;
    size_t early = 0;
    std::vector<SpectrumResult> found = collectCarriers(psd, fs, segments, choice.on || all ? 16 : kFewRounds, &first, &early);
    if (all) {
        *all = found;
        std::sort(all->begin(), all->end(), [](const SpectrumResult& a, const SpectrumResult& b) { return a.centerHz < b.centerHz; });
    }
    if (choice.on && !found.empty()) {
        // The chosen one may be too weak in this look, or not on the air yet. Another one is no replacement for it.
        std::vector<CarrierChoice::Seen> list;
        for (const auto& r : found) list.push_back({r.centerHz, r.rateHz});
        const int k = choice.findMoved(list, fs);
        return k >= 0 ? found[(size_t)k] : SpectrumResult();
    }
    found.resize(early);          // nothing chosen: one of the strongest
    if (found.empty()) return first;
    double top = -1e30;
    for (const auto& r : found) top = std::max(top, (double)r.levelDb);
    const SpectrumResult* best = &found[0];
    for (const auto& r : found)
        if (r.levelDb >= top - 12.0 && std::fabs(r.centerHz) < std::fabs(best->centerHz)) best = &r;
    return *best;
}

} // namespace dvbs
} // namespace dect2
