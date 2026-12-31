// Iridium radio layer: burst detector and per-burst DQPSK demodulator (see iridium_phy.h for the sources of the constants).
#include "dect2/iridium/iridium_phy.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/common/stage_prof.h"
#include "dect2/dsp/fast_phase.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/spin.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace dect2 {
namespace iridium {

const uint8_t kUwDl[kUwLen] = {0, 2, 2, 2, 2, 0, 0, 0, 2, 0, 0, 2};
const uint8_t kUwUl[kUwLen] = {2, 2, 0, 0, 0, 2, 0, 0, 2, 0, 2, 2};
const char* const kUwDlBits = "001100000011000011110011";
const char* const kUwUlBits = "110011000011110011111100";

int nearestChannel(double hz) {
    return (int)std::floor((hz - kBaseHz) / kChannelHz);
}

std::vector<uint8_t> burstSymbols(const std::vector<uint8_t>& bits, bool downlink, int preambleSymbols) {
    std::vector<uint8_t> s;
    s.reserve(preambleSymbols + kUwLen + bits.size() / 2 + 1);
    for (int i = 0; i < preambleSymbols; i++) s.push_back(downlink ? 0 : ((preambleSymbols - i) % 2 ? 0 : 2));
    const uint8_t* uw = downlink ? kUwDl : kUwUl;
    for (int i = 0; i < kUwLen; i++) s.push_back(uw[i]);
    int cur = uw[kUwLen - 1];
    for (size_t i = 0; i < bits.size(); i += 2) {
        const int b0 = bits[i] & 1, b1 = i + 1 < bits.size() ? (bits[i + 1] & 1) : 0;
        cur = (cur + dqpskStep(b0, b1)) & 3;
        s.push_back((uint8_t)cur);
    }
    return s;
}

void symbolsToBits(const uint8_t* sym, size_t n, int ref, std::vector<uint8_t>& bits) {
    bits.clear();
    bits.reserve(2 * n);
    for (size_t i = 0; i < n; i++) {
        const int p = dqpskPair((sym[i] - ref) & 3);
        bits.push_back((uint8_t)(p >> 1));
        bits.push_back((uint8_t)(p & 1));
        ref = sym[i];
    }
}

int uwDistance(const uint8_t* sym, bool downlink) {
    const uint8_t* uw = downlink ? kUwDl : kUwUl;
    int d = 0;
    for (int i = 0; i < kUwLen; i++) {
        int e = std::abs((int)sym[i] - (int)uw[i]);
        if (e == 3) e = 1;
        d += e;
    }
    return d;
}

std::vector<float> rrcTaps(double sps, double alpha, int halfSpan) {
    const int half = (int)std::ceil(halfSpan * sps);
    std::vector<float> h(2 * half + 1);
    double e = 0;
    for (int i = -half; i <= half; i++) {
        const double t = i / sps;
        double v;
        if (std::fabs(t) < 1e-9) v = 1 - alpha + 4 * alpha / M_PI;
        else if (std::fabs(std::fabs(4 * alpha * t) - 1) < 1e-9)
            v = alpha / std::sqrt(2.0) * ((1 + 2 / M_PI) * std::sin(M_PI / (4 * alpha)) + (1 - 2 / M_PI) * std::cos(M_PI / (4 * alpha)));
        else
            v = (std::sin(M_PI * t * (1 - alpha)) + 4 * alpha * t * std::cos(M_PI * t * (1 + alpha))) / (M_PI * t * (1 - (4 * alpha * t) * (4 * alpha * t)));
        h[i + half] = (float)v;
        e += v * v;
    }
    const double g = 1 / std::sqrt(e);
    for (auto& v : h) v = (float)(v * g);
    return h;
}

// ---------------------------------------------------------------- detector

namespace {
constexpr double kLookBack = 10e-3;       // how far the search goes back when the watch sees something, seconds
constexpr float kRowPeak = 20.f;          // the watch: one bin of one row this far over the noise floor ...
constexpr float kRowMean = 3.2f;          // ... or three bins side by side over the last rows, where a bin counts as kRowTop at most:
constexpr float kRowTop = 8.f;            //     an impulse is over with its row
constexpr float kRowStrong = 60.f;        // a burst with such a bin has shown in one of the kStrongRows rows since it began
constexpr int kStrongRows = 6;
enum { kSeen = 1 << 20, kSeenStrong = 1 << 21 };
} // namespace

void BurstDetector::configure(double rate, double thresholdDb) {
    rate_ = rate;
    // about 10 kHz bins: a 16 symbol preamble (640 us) spans several FFT frames even at 2 Msps
    fft_ = 64;
    while (fft_ < rate / 12000.0 && fft_ < 8192) fft_ *= 2;
    log2n_ = 0;
    while ((1 << log2n_) < fft_) log2n_++;
    win_.resize(fft_);
    for (int i = 0; i < fft_; i++) win_[i] = (float)(0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / fft_));
    re_.assign(fft_, 0); im_.assign(fft_, 0); pow_.assign(fft_, 0); prev_.assign(fft_, 0); sum_.assign(fft_, 0); noise_.assign(fft_, 0);
    seen_.assign(fft_, 0); floorNew_.assign(fft_, 0); floorOld_.assign(fft_, 0);
    hop_ = std::clamp((int)std::lround(0.45e-3 * rate / fft_), 2, 4);
    keep_ = (uint64_t)std::ceil(kLookBack * rate / fft_) + 1;
    hist_.assign((size_t)keep_ * fft_, cf32(0, 0));
    setThreshold(thresholdDb);
    thrCont_ = 2.0f;
    const double bin = rate / fft_;
    cBins_ = std::max(1, (int)std::lround(15e3 / bin));    // the burst's own bins for "still there"
    // longest burst: long preamble + unique word + simplex maximum, plus a little
    maxFrames_ = (int)std::ceil((kPreambleLong + kUwLen + kMaxSymbolsSimplex + 8) / kSymbolRate * rate / fft_);
    reset();
}

void BurstDetector::setThreshold(double thresholdDb) {
    thr_ = (float)std::pow(10.0, thresholdDb / 10);
    // two frames summed (a 16 symbol preamble spans several): the threshold with the same false alarm rate as one frame at thr_
    // (exponential noise power per bin: P = exp(-T) for one frame, (1 + T) exp(-T) for the sum of two)
    double t2 = 2 * thr_;
    for (int i = 0; i < 20; i++) t2 = thr_ + std::log(1 + t2);
    thr2_ = (float)t2;
    lazy_ = thresholdDb >= 12;   // below that the search itself reacts to bursts weaker than the watch would see
}

void BurstDetector::reset() {
    fill_ = 0; pos_ = 0; frames_ = 0;
    started_ = false; idle_ = false;
    searched_ = busyUntil_ = floorAt_ = 0;
    act_.clear();
    std::fill(noise_.begin(), noise_.end(), 0.f);
    std::fill(prev_.begin(), prev_.end(), 0.f);
    std::fill(seen_.begin(), seen_.end(), 0.f);
}

void BurstDetector::feed(const cf32* x, size_t n, std::vector<DetectedBurst>& out) {
    if (fft_ == 0) return;
    out_ = &out;
    while (n > 0) {
        const size_t take = std::min(n, (size_t)fft_ - fill_);
        std::copy(x, x + take, hist_.begin() + (size_t)(frames_ % keep_) * fft_ + fill_);
        fill_ += take; x += take; n -= take; pos_ += take;
        if (fill_ == (size_t)fft_) { frame(); frames_++; fill_ = 0; }
    }
    out_ = nullptr;
}

void BurstDetector::finish(const Active& a, std::vector<DetectedBurst>& out) {
    DetectedBurst b;
    const uint64_t pre = 2 * (uint64_t)fft_ + (uint64_t)(2e-4 * rate_);
    const uint64_t post = (uint64_t)fft_ + (uint64_t)(8e-4 * rate_);
    const uint64_t s = a.startFrame * (uint64_t)fft_;
    b.start = s > pre ? s - pre : 0;
    b.end = (a.lastFrame + 1) * (uint64_t)fft_ + post;
    b.freqHz = a.freqHz;
    b.peakDb = a.peakDb;
    b.core0 = s > (uint64_t)fft_ ? s - (uint64_t)fft_ : 0;   // the first frame may hold the end of the ramp only
    b.core1 = (a.lastFrame + 2) * (uint64_t)fft_;
    out.push_back(b);
}

// ---------------------------------------------------------------- detector kernels (vectorised: one pass each, AVX2 copy picked at run time)
namespace {
// re/im = windowed samples (the interleaved input split into two arrays)
DECT2_SIMD_BODY void windowSplitBody(const float* __restrict in, const float* __restrict win, float* __restrict re, float* __restrict im, int n) {
    for (int i = 0; i < n; i++) { re[i] = in[2 * i] * win[i]; im[i] = in[2 * i + 1] * win[i]; }
}
DECT2_AVX2_DISPATCH(void, windowSplit, (const float* in, const float* win, float* re, float* im, int n), (in, win, re, im, n))

// pw = |X|^2; returns non-zero when some bin could start a burst (the same two tests the peak search makes), so that the search is skipped
// for the frames of pure noise (nearly all of them)
DECT2_SIMD_BODY int powerScanBody(const float* re, const float* im, float* pw, const float* prev, const float* noise, int n, float thr, float thr2) {
    int any = 0;
    for (int k = 0; k < n; k++) {
        const float p = re[k] * re[k] + im[k] * im[k];
        pw[k] = p;
        const float nf = noise[k];
        const bool one = p > thr * nf;
        const bool two = (p + prev[k] > thr2 * nf) & (std::min(p, prev[k]) >= 4.f * nf);
        any |= (int)(one | two);
    }
    return any;
}
DECT2_AVX2_DISPATCH(int, powerScan, (const float* re, const float* im, float* pw, const float* prev, const float* noise, int n, float thr, float thr2), (re, im, pw, prev, noise, n, thr, thr2))

// the noise floor follows quiet bins quickly and creeps up under a signal
DECT2_SIMD_BODY void noiseUpdateBody(const float* __restrict pw, float* __restrict nf, int n, float creep) {
    for (int k = 0; k < n; k++) {
        const float p = pw[k], v = nf[k];
        const float quiet = v + (p - v) * (1.f / 64.f), loud = v * creep;
        const float r = p < 4.f * v ? quiet : loud;
        nf[k] = r < 1e-20f ? 1e-20f : r;
    }
}
DECT2_AVX2_DISPATCH(void, noiseUpdate, (const float* pw, float* nf, int n, float creep), (pw, nf, n, creep))

// One row of the watch: the running mean of the bins. Returns the number of bins below half the noise floor, with kSeen and kSeenStrong when
// a bin is above kRowPeak and kRowStrong.
DECT2_SIMD_BODY int rowScanBody(const float* __restrict pw, const float* __restrict nf, float* __restrict seen, int n) {
    int peak = 0, strong = 0, low = 0;
    for (int k = 0; k < n; k++) {
        const float p = pw[k], v = nf[k], top = kRowTop * v, q = p < top ? p : top;
        seen[k] += (q - seen[k]) * 0.2f;
        peak |= (int)(p > kRowPeak * v);
        strong |= (int)(p > kRowStrong * v);
        low += (int)(p < 0.5f * v);
    }
    return low | (peak ? kSeen : 0) | (strong ? kSeenStrong : 0);
}
DECT2_AVX2_DISPATCH(int, rowScan, (const float* pw, const float* nf, float* seen, int n), (pw, nf, seen, n))

// non-zero when three bins side by side are above kRowMean times their noise floor
DECT2_SIMD_BODY int triplesBody(const float* __restrict seen, const float* __restrict nf, int n) {
    int any = 0;
    for (int k = 0; k + 2 < n; k++) any |= (int)(seen[k] + seen[k + 1] + seen[k + 2] > kRowMean * (nf[k] + nf[k + 1] + nf[k + 2]));
    return any;
}
DECT2_AVX2_DISPATCH(int, triples, (const float* seen, const float* nf, int n), (seen, nf, n))

DECT2_SIMD_BODY void powersBody(const float* __restrict re, const float* __restrict im, float* __restrict pw, int n) {
    for (int k = 0; k < n; k++) pw[k] = re[k] * re[k] + im[k] * im[k];
}
DECT2_AVX2_DISPATCH(void, powers, (const float* re, const float* im, float* pw, int n), (re, im, pw, n))
} // namespace

bool BurstDetector::transform(uint64_t f) {
    DECT2_STAGE("irid.fft");
    const cf32* x = &hist_[(size_t)(f % keep_) * fft_];
    // samples a radio lost come as zeros: they say nothing about the noise
    if (x[0] == cf32(0, 0) && x[fft_ / 2] == cf32(0, 0) && std::all_of(x, x + fft_, [](const cf32& v) { return v == cf32(0, 0); })) return false;
    windowSplit(reinterpret_cast<const float*>(x), win_.data(), re_.data(), im_.data(), fft_);
    fftSplit(re_.data(), im_.data(), log2n_, false);
    return true;
}

int BurstDetector::watch() {
    int r = rowScan(pow_.data(), noise_.data(), seen_.data(), fft_);
    // noise alone is below half its mean in 39 % of the bins: the level has dropped when it is far more, and the search learns it sooner
    if ((r & (kSeen - 1)) > 0.6 * fft_ || triples(seen_.data(), noise_.data(), fft_)) r |= kSeen;
    r &= kSeen | kSeenStrong;
    if (r) seen_ = noise_;   // it starts afresh: a weak burst shows again and the search goes on where it stopped
    return r;
}

void BurstDetector::frame() {
    DECT2_STAGE("irid.scan");
    const uint64_t f = frames_;
    if (!idle_) {
        search(f);
        searched_ = f + 1;
        if (!lazy_ || !started_ || !act_.empty() || f < 256 || f < busyUntil_) return;
        idle_ = true;
        floorNew_ = floorOld_ = noise_;
        floorAt_ = f;
        return;
    }
    if (f % (uint64_t)hop_ != 0 || !transform(f)) return;
    powers(re_.data(), im_.data(), pow_.data(), fft_);
    const int seen = watch();
    if (!seen) {
        noiseUpdate(pow_.data(), noise_.data(), fft_, 1.002f * (hop_ > 2 ? 1.002f : 1.f) * (hop_ > 3 ? 1.002f : 1.f) * 1.002f);
        if (f - floorAt_ >= keep_) { floorOld_.swap(floorNew_); floorNew_ = noise_; floorAt_ = f; }
        return;
    }
    idle_ = false;
    busyUntil_ = f + 2 * (uint64_t)hop_;
    noise_ = floorOld_;
    const uint64_t back = (seen & kSeenStrong) ? std::min<uint64_t>(keep_, (uint64_t)(kStrongRows * hop_)) : keep_;
    uint64_t g = f + 1 > back ? f + 1 - back : 0;
    if (g > searched_) std::fill(prev_.begin(), prev_.end(), 0.f);   // the frame before is not adjacent
    else g = searched_;
    for (; g <= f; g++) search(g);
    searched_ = f + 1;
}

void BurstDetector::search(uint64_t f) {
    const int N = fft_;
    if (!transform(f)) {
        std::fill(prev_.begin(), prev_.end(), 0.f);
        for (const Active& ac : act_) finish(ac, *out_);
        act_.clear();
        return;
    }
    const bool candidates = powerScan(re_.data(), im_.data(), pow_.data(), prev_.data(), noise_.data(), N, thr_, thr2_) != 0;
    if (!started_) {   // start from the median over the band: bursts cover a few bins at most
        started_ = true;
        std::vector<float> v(pow_);
        std::nth_element(v.begin(), v.begin() + N / 2, v.end());
        const float m = std::max(v[N / 2], 1e-20f);
        std::fill(noise_.begin(), noise_.end(), m);
        prev_ = pow_;
        return;
    }
    if (lazy_ && f == frames_ && f % (uint64_t)hop_ == 0 && watch()) busyUntil_ = f + 2 * (uint64_t)hop_;
    const double bin = rate_ / N;
    // peaks over the threshold
    std::vector<DetectedBurst>& out = *out_;
    if (candidates) for (int k = 0; k < N; k++) sum_[k] = pow_[k] + prev_[k];
    for (int k = 0; candidates && k < N; k++) {
        // one strong frame, or two weaker ones in a row
        const float* q = pow_.data();
        float p = pow_[k];
        if (p <= thr_ * noise_[k]) {
            // both frames clearly up (not the last frame of a burst that has just ended plus noise)
            if (sum_[k] <= thr2_ * noise_[k] || std::min(pow_[k], prev_[k]) < 4.f * noise_[k]) continue;
            q = sum_.data();
            p = sum_[k];
        }
        const float pl = q[(k + N - 1) % N], pr = q[(k + 1) % N];
        if (p < pl || p < pr) continue;
        // parabolic interpolation on the log power (Hann window)
        const double a = std::log(pl + 1e-30), b = std::log(p + 1e-30), c = std::log(pr + 1e-30);
        const double den = a - 2 * b + c;
        double d = std::fabs(den) > 1e-12 ? 0.5 * (a - c) / den : 0;
        d = std::clamp(d, -0.5, 0.5);
        const int ks = k < N / 2 ? k : k - N;
        const double fh = (ks + d) * bin;
        const float db = 10.f * std::log10(p / (q == pow_.data() ? noise_[k] : 2 * noise_[k]));
        bool known = false;
        for (auto& ac : act_) {
            if (std::fabs(fh - ac.freqHz) < 30e3) {
                known = true;
                // the carrier of the preamble comes first: keep the strongest peak of the first frames
                if (f - ac.startFrame < 3 && db > ac.peakDb) { ac.freqHz = fh; ac.bin = k; }
                ac.peakDb = std::max(ac.peakDb, db);
                ac.lastFrame = f; ac.quiet = 0;
                break;
            }
        }
        if (!known) {
            // the spectral skirts of a very strong burst are not bursts of their own
            for (const auto& ac : act_)
                if (std::fabs(fh - ac.freqHz) < 110e3 && ac.peakDb > db + 25) { known = true; break; }
        }
        if (!known && act_.size() < 512) act_.push_back(Active{fh, k, f, f, db, 0});
    }
    // bursts without a new peak: still above the noise in their channel?
    for (size_t i = 0; i < act_.size();) {
        Active& ac = act_[i];
        bool done = false;
        if (ac.lastFrame != f) {
            double ps = 0, ns = 0;
            for (int j = -cBins_; j <= cBins_; j++) { const int k = (ac.bin + j + N) % N; ps += pow_[k]; ns += noise_[k]; }
            if (ps > thrCont_ * ns) { ac.lastFrame = f; ac.quiet = 0; }
            else if (++ac.quiet >= 2) done = true;
        }
        if ((int)(f - ac.startFrame) > maxFrames_) done = true;
        if (done) { finish(ac, out); act_[i] = act_.back(); act_.pop_back(); }
        else i++;
    }
    // noise floor: follow quiet bins quickly, creep up slowly under a signal (a steady spur becomes noise in a fraction of a second)
    noiseUpdate(pow_.data(), noise_.data(), N, 1.002f);
    prev_.swap(pow_);
}

// ---------------------------------------------------------------- demodulator

namespace {
typedef float V4 __attribute__((vector_size(16)));
DECT2_SIMD_BODY void ld4(V4& v, const float* p) { std::memcpy(&v, p, 16); }

// out[j] = sum over k of in[j M + k] (a + i b)[k], both complex, j = 0 .. n - 1. a4 holds the taps as (re, -im), b4 as (im, re); k2 floats each,
// a multiple of 8.
DECT2_SIMD_BODY void turnDecimateBody(const float* in, size_t M, const float* a4, const float* b4, int k2, float* out, size_t n) {
    for (size_t j = 0; j < n; j++, in += 2 * M) {
        V4 r0 = {0, 0, 0, 0}, r1 = r0, q0 = r0, q1 = r0;
        for (int t = 0; t < k2; t += 8) {
            V4 x0, x1, a, b, c, d;
            ld4(x0, in + t); ld4(x1, in + t + 4);
            ld4(a, a4 + t); ld4(b, a4 + t + 4); ld4(c, b4 + t); ld4(d, b4 + t + 4);
            r0 += x0 * a; r1 += x1 * b; q0 += x0 * c; q1 += x1 * d;
        }
        r0 += r1; q0 += q1;
        out[2 * j] = (r0[0] + r0[1]) + (r0[2] + r0[3]);
        out[2 * j + 1] = (q0[0] + q0[1]) + (q0[2] + q0[3]);
    }
}
DECT2_AVX2_DISPATCH(void, turnDecimate, (const float* in, size_t M, const float* a4, const float* b4, int k2, float* out, size_t n), (in, M, a4, b4, k2, out, n))

DECT2_SIMD_BODY void toFloatBody(const int16_t* __restrict in, float* __restrict out, size_t n) {
    for (size_t i = 0; i < n; i++) out[i] = (float)in[i] * (1.f / 8192);
}
DECT2_AVX2_DISPATCH(void, toFloat, (const int16_t* in, float* out, size_t n), (in, out, n))

constexpr int kPhases = 64;        // the matched filter is tabled this many times a sample
// the matched filter at n instants t0, t0 + dt, ... (samples of x, x[0] the first one the filter may touch is `reach` before t = 0)
DECT2_SIMD_BODY void matchedBody(const float* x, const float* tab, int k2, double t0, double dt, int n, float* out) {
    for (int j = 0; j < n; j++) {
        const double t = t0 + j * dt;
        const int i = (int)t, ph = (int)((t - i) * kPhases + 0.5);
        const float *p = x + 2 * (size_t)i, *h = tab + (size_t)ph * k2;
        V4 s0 = {0, 0, 0, 0}, s1 = s0;
        for (int q = 0; q < k2; q += 8) {
            V4 x0, x1, a, b;
            ld4(x0, p + q); ld4(x1, p + q + 4); ld4(a, h + q); ld4(b, h + q + 4);
            s0 += x0 * a; s1 += x1 * b;
        }
        s0 += s1;
        out[2 * j] = s0[0] + s0[2];
        out[2 * j + 1] = s0[1] + s0[3];
    }
}
DECT2_AVX2_DISPATCH(void, matched, (const float* x, const float* tab, int k2, double t0, double dt, int n, float* out), (x, tab, k2, t0, dt, n, out))

constexpr int kGrid = 4;                                  // the unique word search looks this many times a symbol
constexpr int kKnown = kPreambleShort + kUwLen;           // the symbols it knows: the end of the preamble and the unique word
constexpr int kBlock = 32;                                // positions in one go
struct Known {
    uint8_t ref[2][kKnown];         // 0 downlink, 1 uplink
    int same[kKnown], diff[kKnown], nSame = 0, nDiff = 0;   // symbols whose step from the one before is the same in both, and opposite
    float sgn[kKnown];              // the sign of the downlink step
    Known() {
        for (int j = 0; j < kPreambleShort; j++) { ref[0][j] = 0; ref[1][j] = (kPreambleShort - j) % 2 ? 0 : 2; }
        for (int j = 0; j < kUwLen; j++) { ref[0][kPreambleShort + j] = kUwDl[j]; ref[1][kPreambleShort + j] = kUwUl[j]; }
        sgn[0] = 0;
        for (int j = 1; j < kKnown; j++) {
            const bool d = ref[0][j] == ref[0][j - 1], u = ref[1][j] == ref[1][j - 1];
            sgn[j] = d ? 1.f : -1.f;
            if (d == u) same[nSame++] = j; else diff[nDiff++] = j;
        }
    }
};
const Known& known() { static const Known k; return k; }

// The differential correlation at kBlock positions: d = re, im, magnitude of the steps, each from the first position on. a: the squared
// match (0 .. 1) of the downlink word, b: of the uplink word
DECT2_SIMD_BODY void uwScanBody(const float* __restrict re, const float* __restrict im, const float* __restrict mag, const Known& kn, float* __restrict a, float* __restrict b) {
    float sr[kBlock] = {}, si[kBlock] = {}, dr[kBlock] = {}, di[kBlock] = {}, e[kBlock] = {};
    for (int q = 0; q < kn.nSame; q++) {
        const int o = kn.same[q] * kGrid; const float g = kn.sgn[kn.same[q]];
        for (int p = 0; p < kBlock; p++) { sr[p] += g * re[o + p]; si[p] += g * im[o + p]; e[p] += mag[o + p]; }
    }
    for (int q = 0; q < kn.nDiff; q++) {
        const int o = kn.diff[q] * kGrid; const float g = kn.sgn[kn.diff[q]];
        for (int p = 0; p < kBlock; p++) { dr[p] += g * re[o + p]; di[p] += g * im[o + p]; e[p] += mag[o + p]; }
    }
    for (int p = 0; p < kBlock; p++) {
        const float n = 1.f / (e[p] * e[p] + 1e-30f);
        const float ar = sr[p] + dr[p], ai = si[p] + di[p], br = sr[p] - dr[p], bi = si[p] - di[p];
        a[p] = (ar * ar + ai * ai) * n; b[p] = (br * br + bi * bi) * n;
    }
}
DECT2_AVX2_DISPATCH(void, uwScan, (const float* re, const float* im, const float* mag, const Known& kn, float* a, float* b), (re, im, mag, kn, a, b))

DECT2_SIMD_BODY void stepsBody(const float* __restrict g, float* __restrict re, float* __restrict im, float* __restrict mag, int n) {   // g[k] g*[k - kGrid]
    for (int k = 0; k < n; k++) {
        const float a = g[2 * k], b = g[2 * k + 1], c = g[2 * (k - kGrid)], d = g[2 * (k - kGrid) + 1];
        const float r = a * c + b * d, i = b * c - a * d;
        re[k] = r; im[k] = i; mag[k] = std::sqrt(r * r + i * i);
    }
}
DECT2_AVX2_DISPATCH(void, steps, (const float* g, float* re, float* im, float* mag, int n), (g, re, im, mag, n))

inline cf32 mul(cf32 a, cf32 b) { return cf32(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); }
inline cf32 mulConj(cf32 a, cf32 b) { return cf32(a.real() * b.real() + a.imag() * b.imag(), a.imag() * b.real() - a.real() * b.imag()); }
inline int quadrant(cf32 y) {    // iridium_qpsk_demod_impl.cc demod_qpsk
    if (y.real() >= 0) return y.imag() >= 0 ? 0 : 3;
    return y.imag() >= 0 ? 1 : 2;
}
const cf32 kPoint[4] = {cf32(M_SQRT1_2, M_SQRT1_2), cf32(-M_SQRT1_2, M_SQRT1_2), cf32(-M_SQRT1_2, -M_SQRT1_2), cf32(M_SQRT1_2, -M_SQRT1_2)};

// e^{-j step k}, k = 0, 1, ..
struct Turn {
    double c = 1, s = 0, dc, ds;
    explicit Turn(double step, double start = 0) : c(std::cos(start)), s(-std::sin(start)), dc(std::cos(step)), ds(-std::sin(step)) {}
    cf32 next() {
        const cf32 v((float)c, (float)s);
        const double t = c * dc - s * ds;
        s = c * ds + s * dc; c = t;
        return v;
    }
};
// n boxcars of m samples one after another, unit gain
std::vector<double> boxes(int m, int n) {
    std::vector<double> a(1, 1.0), b;
    for (int st = 0; st < n; st++) {
        b.assign(a.size() + m - 1, 0.0);
        for (size_t i = 0; i < a.size(); i++) for (int k = 0; k < m; k++) b[i + k] += a[i] / m;
        a.swap(b);
    }
    return a;
}
// its gain at f (cycles a sample)
double boxesGain(double f, int m, int n) {
    const double d = m * std::sin(M_PI * f);
    return std::fabs(d) < 1e-12 ? 1.0 : std::pow(std::sin(M_PI * f * m) / d, n);
}
constexpr int kBoxes1 = 2, kBoxes2 = 5;
constexpr double kRate1 = 1e6, kRate2 = 5 * kSymbolRate;   // the least rates after the two steps, where the input allows
} // namespace

void BurstDemod::configure(double inputRate) {
    rate_ = inputRate;
    m1_ = std::max(1, (int)std::floor(inputRate / kRate1));
    fs1_ = inputRate / m1_;
    m2_ = std::max(1, (int)std::floor(fs1_ / kRate2));
    fs2_ = fs1_ / m2_;
    sps_ = fs2_ / kSymbolRate;
    h1_ = boxes(m1_, kBoxes1);
    h2_ = boxes(m2_, kBoxes2);
    delay_ = 0.5 * (double)(h2_.size() - 1) * m1_ + 0.5 * (double)(h1_.size() - 1);
    // Matched filter: a root raised cosine over 5 symbols either side with the droop of the two steps taken out. Its gain for a carrier is what
    // it was when the filter ran at 10 to 20 samples a symbol, so that levels stay comparable.
    const int half = (int)std::ceil(5 * sps_);
    reach_ = half;
    mfLen_ = (2 * (2 * half + 1) + 7) & ~7;
    mf_.assign((size_t)(kPhases + 1) * mfLen_, 0.f);
    constexpr int NF = 128;
    double gain[NF + 1], sum = 0;
    const double top = (1 + kRrcAlpha) / 2 * kSymbolRate, bottom = (1 - kRrcAlpha) / 2 * kSymbolRate;
    for (int i = 0; i <= NF; i++) {
        const double f = top * i / NF, c = f <= bottom ? 1.0 : std::cos(M_PI / 2 * (f - bottom) / (top - bottom));
        gain[i] = c / (boxesGain(f / rate_, m1_, kBoxes1) * boxesGain(f / fs1_, m2_, kBoxes2)) * (i == 0 || i == NF ? 0.5 : 1.0);
    }
    std::vector<double> h((size_t)(kPhases + 1) * (2 * half + 1));
    for (int ph = 0; ph <= kPhases; ph++)
        for (int k = -half; k <= half; k++) {
            const double t = (k - (double)ph / kPhases) / fs2_, w = 2 * M_PI * top / NF * t, dc = 2 * std::cos(w);
            double a = 1, b = std::cos(w), v = gain[0];     // cos(i w) one from the other
            if (std::fabs(t) * kSymbolRate <= 5.0 + 1e-9) for (int i = 1; i <= NF; i++) { v += gain[i] * b; const double c = dc * b - a; a = b; b = c; }
            else v = 0;
            h[(size_t)ph * (2 * half + 1) + k + half] = v;
            if (ph == 0) sum += v;
        }
    const double g = std::sqrt(inputRate / std::max(1.0, std::floor(inputRate / 500e3)) / 2 / kSymbolRate) / sum;
    for (int ph = 0; ph <= kPhases; ph++)
        for (int k = 0; k <= 2 * half; k++) mf_[(size_t)ph * mfLen_ + 2 * k] = mf_[(size_t)ph * mfLen_ + 2 * k + 1] = (float)(g * h[(size_t)ph * (2 * half + 1) + k]);
}

// the filter h turned by hz at the given rate, laid out for turnDecimate
void BurstDemod::turnTaps(const std::vector<double>& h, double hz, double rate) {
    const size_t k2 = (2 * h.size() + 7) & ~(size_t)7;
    ta_.assign(k2, 0.f); tb_.assign(k2, 0.f);
    Turn w(2 * M_PI * hz / rate);
    for (size_t k = 0; k < h.size(); k++) {
        const cf32 v = w.next();
        const float re = (float)h[k] * v.real(), im = (float)h[k] * v.imag();
        ta_[2 * k] = re; ta_[2 * k + 1] = -im; tb_[2 * k] = im; tb_[2 * k + 1] = re;
    }
}

template <class Read> bool BurstDemod::firstStep(size_t n, double freqHz, Read read) {
    DECT2_STAGE("irid.prep");
    freq1_ = freqHz;
    n1_ = 0;
    const size_t L = h1_.size();
    if (rate_ <= 0 || n < std::max<size_t>(L, (size_t)(rate_ / kSymbolRate * (kKnown + 4)))) return false;
    n1_ = (n - L) / m1_ + 1;
    turnTaps(h1_, freqHz, rate_);
    const size_t pad = h2_.size() + 8;
    s1_.resize(n1_ + pad);
    std::fill(s1_.end() - (long)pad, s1_.end(), cf32(0, 0));
    // the input in pieces that stay in the first cache
    const size_t per = std::max<size_t>(1, 1536 / m1_), len = (per - 1) * m1_ + L;
    in_.assign(len + 8, cf32(0, 0));
    for (size_t j = 0; j < n1_; j += per) {
        const size_t m = std::min(per, n1_ - j);
        read(j * m1_, (m - 1) * m1_ + L, in_.data());
        turnDecimate(reinterpret_cast<const float*>(in_.data()), (size_t)m1_, ta_.data(), tb_.data(), (int)ta_.size(), reinterpret_cast<float*>(&s1_[j]), m);
    }
    dsp::spin(s1_.data(), s1_.data(), n1_, 0, -2 * M_PI * freqHz / fs1_);
    return true;
}

bool BurstDemod::load(const cf32* x, size_t n, double freqHz) {
    return firstStep(n, freqHz, [&](size_t i, size_t m, cf32* out) { std::copy(x + i, x + i + m, out); });
}

bool BurstDemod::load(const int16_t* ring, size_t mask, uint64_t start, size_t n, double freqHz) {
    return firstStep(n, freqHz, [&](size_t i, size_t m, cf32* out) {
        const size_t s = (size_t)((start + i) & mask), a = std::min(m, mask + 1 - s);
        toFloat(ring + 2 * s, reinterpret_cast<float*>(out), 2 * a);
        if (a < m) toFloat(ring, reinterpret_cast<float*>(out + a), 2 * (m - a));
    });
}

// the second step: the band around freqHz at fs2_, with room for the matched filter on both sides
void BurstDemod::centre(double freqHz) {
    freq2_ = freqHz;
    const size_t L = h2_.size();
    n2_ = n1_ > L ? (n1_ - L) / m2_ + 1 : 0;
    s2_.assign(n2_ + 2 * (size_t)reach_ + 8, cf32(0, 0));
    if (n2_ == 0) return;
    turnTaps(h2_, freqHz - freq1_, fs1_);
    cf32* o = &s2_[reach_];
    turnDecimate(reinterpret_cast<const float*>(s1_.data()), (size_t)m2_, ta_.data(), tb_.data(), (int)ta_.size(), reinterpret_cast<float*>(o), n2_);
    if (freqHz != freq1_) dsp::spin(o, o, n2_, 0, -2 * M_PI * (freqHz - freq1_) / fs2_);
}

inline void BurstDemod::filterAt(double t0, double dt, int n, cf32* out) const {
    matched(reinterpret_cast<const float*>(s2_.data()), mf_.data(), mfLen_, t0, dt, n, reinterpret_cast<float*>(out));
}

// the power of a burst whose centre lies hz from the one the band is set to: a few symbols of it are enough
double BurstDemod::powerAt(double hz) {
    const int T = mfLen_ / 2;
    ta_.resize((size_t)mfLen_); tb_.resize((size_t)mfLen_);
    Turn w(2 * M_PI * hz / fs2_);
    for (int k = 0; k < T; k++) {
        const cf32 v = w.next();
        const float h = mf_[2 * (size_t)k];
        ta_[2 * k] = h * v.real(); ta_[2 * k + 1] = -h * v.imag(); tb_[2 * k] = h * v.imag(); tb_[2 * k + 1] = h * v.real();
    }
    const size_t step = (size_t)std::ceil(1.3 * sps_), n = std::min<size_t>(n2_ / step, 120);
    std::vector<cf32> y(n);
    turnDecimate(reinterpret_cast<const float*>(s2_.data()), step, ta_.data(), tb_.data(), mfLen_, reinterpret_cast<float*>(y.data()), n);
    double p = 0;
    for (const cf32& v : y) p += v.real() * v.real() + v.imag() * v.imag();
    return p;
}

// Finds the unique word: differential correlation over the last 16 preamble symbols and the word itself, then the instant at which these
// symbols add up best, then carrier and phase from them.
void BurstDemod::locate(Lock& k) {
    DECT2_STAGE("irid.uw");
    k = Lock();
    const Known& kn = known();
    const double dt = sps_ / kGrid;
    const int nGrid = (int)(((double)n2_ - 1) / dt);
    // the unique word starts within the first long preamble + the detector's margin
    const int lastP = std::min(nGrid - kGrid * (kKnown + 1) - 1, (int)((kPreambleLong + 24) * kGrid + 0.6e-3 * kSymbolRate * kGrid));
    if (lastP < 1) return;
    const int room = lastP + 1 + kBlock + kGrid * kKnown;
    grid_.assign((size_t)room + kGrid, cf32(0, 0));      // grid_[kGrid + i]: the filter at i dt
    dRe_.assign((size_t)room, 0.f); dIm_.assign((size_t)room, 0.f); dMag_.assign((size_t)room, 0.f);
    int have = 0, best = -1;
    float bestM = 0;
    for (int p = 0; p <= lastP; p += kBlock) {
        const int need = std::min(p + kBlock + kGrid * kKnown, nGrid);
        if (need > have) {
            filterAt(have * dt, dt, need - have, &grid_[(size_t)(kGrid + have)]);
            steps(reinterpret_cast<const float*>(&grid_[(size_t)(kGrid + have)]), &dRe_[have], &dIm_[have], &dMag_[have], need - have);
            if (have == 0) for (int i = 0; i < kGrid; i++) dRe_[i] = dIm_[i] = dMag_[i] = 0;
            have = need;
        }
        float a[kBlock], b[kBlock];
        uwScan(&dRe_[p], &dIm_[p], &dMag_[p], kn, a, b);
        for (int i = 0; i < kBlock && p + i <= lastP; i++) {
            if (a[i] > bestM) { bestM = a[i]; best = p + i; k.downlink = true; }
            if (b[i] > bestM) { bestM = b[i]; best = p + i; k.downlink = false; }
        }
    }
    if (best < 0 || bestM < 0.09f) return;
    k.found = true;
    k.ref = kn.ref[k.downlink ? 0 : 1];
    cf32 cc(0, 0);
    for (int j = 1; j < kKnown; j++) {
        const float g = k.ref[j] == k.ref[j - 1] ? 1.f : -1.f;
        cc += cf32(dRe_[best + j * kGrid] * g, dIm_[best + j * kGrid] * g);
    }
    k.omega = std::arg(cc);     // radians a symbol
    // fine timing, half a symbol either side
    cf32 turn[kKnown];
    {
        Turn w(k.omega);
        for (int j = 0; j < kKnown; j++) turn[j] = mulConj(w.next(), kPoint[k.ref[j]]);
    }
    const auto score = [&](const cf32* y, int step) {
        cf32 s(0, 0);
        for (int j = 0; j < kKnown; j++) s += mul(y[j * step], turn[j]);
        return std::sqrt((double)(s.real() * s.real() + s.imag() * s.imag()));
    };
    double s0 = -1;
    int at = best;
    for (int i = -kGrid / 2; i <= kGrid / 2; i++) {
        if (best + i < 0 || best + i + kGrid * (kKnown - 1) >= have) continue;
        const double s = score(&grid_[(size_t)(kGrid + best + i)], kGrid);
        if (s > s0) { s0 = s; at = best + i; }
    }
    const double h = dt / 2;
    double t = at * dt;
    cf32 y[kKnown];
    if (t >= h) {
        filterAt(t - h, sps_, kKnown, y);
        const double a = score(y, 1);
        filterAt(t + h, sps_, kKnown, y);
        const double c = score(y, 1), den = a - 2 * s0 + c;
        if (std::fabs(den) > 1e-12) t += h * std::clamp(0.5 * (a - c) / den, -1.0, 1.0);
    }
    k.t = t;
    // carrier and phase
    filterAt(k.t, sps_, kKnown, y);
    cf32 acc(0, 0), z[kKnown];
    for (int j = 0; j < kKnown; j++) {
        z[j] = mulConj(y[j], kPoint[k.ref[j]]);
        if (j) acc += mulConj(z[j], z[j - 1]);
    }
    if (acc != cf32(0, 0)) k.omega = std::arg(acc);
    cf32 sum(0, 0);
    Turn w(k.omega);
    for (int j = 0; j < kKnown; j++) sum += mul(z[j], w.next());
    k.theta = std::arg(sum);
    uint8_t sym[kKnown];
    Turn v(k.omega, k.theta);
    for (int j = 0; j < kKnown; j++) sym[j] = (uint8_t)quadrant(mul(y[j], v.next()));
    k.distance = uwDistance(sym + kPreambleShort, k.downlink);
}

void BurstDemod::demod(const cf32* x, size_t n, double freqHz, int maxSymbols, DemodResult& out) {
    load(x, n, freqHz);
    run(maxSymbols, out);
}

void BurstDemod::run(int maxSymbols, DemodResult& out) {
    DECT2_STAGE("irid.demod");
    const double f0 = freq1_;
    out = DemodResult();
    out.freqHz = f0;
    if (n1_ == 0) return;
    // a word this far from right does not come right in decode()
    const auto hopeful = [](const Lock& k) { return k.found && k.distance <= 5; };
    const auto offset = [](const Lock& k) { return k.omega * kSymbolRate / (2 * M_PI); };
    centre(f0);
    Lock first;
    locate(first);
    // the usual case: a downlink burst whose carrier the detector found within a few kHz
    bool decoded = false;
    if (hopeful(first) && std::fabs(offset(first)) < 4.2e3) {
        decode(first, maxSymbols, out);
        decoded = true;
        if (out.uwOk && std::fabs(out.freqHz - f0) < 4e3) return;
    }
    // Otherwise centre the filters on the carrier found, or 12.5 kHz either side: an uplink preamble (phase alternating every symbol) shows the
    // detector two lines 12.5 kHz either side of its carrier, and the carrier estimate from symbol to symbol is ambiguous by the symbol rate.
    // The right centre has the most power and gives the cleanest constellation: the likely one first, and a clean one ends it.
    struct Cand { double f, power; };
    Cand c[3];
    int nc = 0;
    if (first.found) c[nc++] = {offset(first), 0};
    c[nc++] = {kSymbolRate / 2, 0};
    c[nc++] = {-kSymbolRate / 2, 0};
    for (int i = 0; i < nc; i++) c[i].power = powerAt(c[i].f) * (i > 0 && first.found && std::fabs(c[i].f - c[0].f) < 1500 ? 0.3 : 1.0);
    std::stable_sort(c, c + nc, [](const Cand& a, const Cand& b) { return a.power > b.power; });
    DemodResult best, r;
    for (int i = 0; i < nc; i++) {
        Lock k;
        centre(f0 + c[i].f);
        locate(k);
        if (k.found && std::fabs(offset(k)) > 4e3) { centre(freq2_ + offset(k)); locate(k); }
        if (!hopeful(k)) continue;
        const double at = freq2_;
        decode(k, maxSymbols, r);
        if (!r.uwOk) continue;
        const bool sure = r.snrDb > 8 && std::fabs(r.freqHz - at) < 4e3;
        if (!best.uwOk || r.snrDb > best.snrDb) best = std::move(r);
        if (sure) break;
    }
    if (best.uwOk) { out = std::move(best); return; }
    if (decoded || !first.found) return;
    centre(f0);
    decode(first, maxSymbols, out);
}

void BurstDemod::decode(const Lock& lock, int maxSymbols, DemodResult& out) {
    DECT2_STAGE("irid.data");
    out = DemodResult();
    out.found = true;
    out.downlink = lock.downlink;
    out.freqHz = freq2_;
    const int nk = kKnown;
    const int maxK = std::min(nk + maxSymbols, (int)(((double)n2_ - 3 - lock.t) / sps_));
    if (maxK < nk + 4) return;
    // The symbols with the carrier of the known ones removed (what is left drifts slowly), up to the end of the burst: three weak symbols in a
    // row. gr-iridium (demod_qpsk) calls a symbol weak below 1/8 of the strongest; noise crosses that often at 20 dB, so weak here is below a
    // third of the mean amplitude of the preamble and unique word.
    y_.resize((size_t)maxK);
    float amp = 0, weak = 0;
    int nEnd = maxK, low = 0;
    Turn turn(lock.omega, lock.theta);
    double omega = lock.omega;
    const auto mag = [&](int k) { return y_[k].real() * y_[k].real() + y_[k].imag() * y_[k].imag(); };
    for (int k0 = 0; k0 < maxK && nEnd == maxK; ) {
        const int m = std::min(k0 == 0 ? nk : 16, maxK - k0);
        filterAt(lock.t + k0 * sps_, sps_, m, &y_[k0]);
        for (int k = k0; k < k0 + m; k++) y_[k] = mul(y_[k], turn.next());
        int k = k0;
        if (k0 == 0) {
            for (int q = 0; q < nk; q++) amp += std::sqrt(mag(q));
            amp /= nk;
            weak = amp * amp / 9;
            k = kPreambleShort;
        }
        for (; k < k0 + m; k++) {
            if (mag(k) < weak) { if (++low == 3) { nEnd = k - 2; break; } }
            else low = 0;
        }
        k0 += m;
    }
    if (nEnd == maxK) {   // the segment ended first: drop weak symbols at its end
        while (nEnd > nk && mag(nEnd - 1) < weak) nEnd--;
    }
    nEnd = std::max(nEnd, nk);
    sym_.resize((size_t)nEnd);
    // Phase through the burst: fourth power (Viterbi and Viterbi) over +-W symbols, unwrapped in quarter turns. No decision feedback, so no
    // cycle slips that run on; a quarter-turn jump costs one symbol, as the differential code only looks at steps.
    {
        const int W = 10, n = nEnd;
        pow4_.resize((size_t)n + 1);
        double ar = 0, ai = 0;
        pow4_[0] = {0, 0};
        for (int k = 0; k < n; k++) {
            const double a = y_[k].real(), b = y_[k].imag(), m2 = a * a + b * b, c = a * a - b * b, d = 2 * a * b;
            if (m2 > 0) { ar += (c * c - d * d) / m2; ai += 2 * c * d / m2; }
            pow4_[k + 1] = {ar, ai};
        }
        double prev = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int k = 0; k < n; k++) {
            const int a = std::max(0, k - W), b = std::min(n, k + W + 1);
            // the points sit at 45 + 90 m degrees: their fourth power points to 180 degrees
            double ph = fastAtan2(-(float)(pow4_[b][1] - pow4_[a][1]), -(float)(pow4_[b][0] - pow4_[a][0])) / 4;
            while (ph - prev > M_PI / 4) ph -= M_PI / 2;
            while (ph - prev < -M_PI / 4) ph += M_PI / 2;
            prev = ph;
            const float p = (float)ph;
            const cf32 r = mul(y_[k], cf32(std::cos(p), -std::sin(p)));
            y_[k] = r;
            sym_[k] = (uint8_t)quadrant(r);
            sx += k; sy += ph; sxx += (double)k * k; sxy += k * ph;
        }
        const double den = n * sxx - sx * sx;
        if (n > 2 && den > 0) omega += (n * sxy - sx * sy) / den;
    }
    const int nData = nEnd - nk;
    out.nSymbols = nData;
    out.uwOk = uwDistance(&sym_[kPreambleShort], lock.downlink) <= 2;
    symbolsToBits(sym_.data() + nk, nData, sym_[nk - 1], out.bits);
    // 4.1: bit reliabilities from the phase step y[k] y*[k-1] turned by -45 degrees: the first bit of the pair is the sign of its imaginary part,
    // the second the inverse sign of its real part (steps 0, 1, 2, 3 quarter turns -> 00, 10, 11, 01), over the mean symbol power
    out.rel.assign(out.bits.size(), 0.f);
    {
        const float norm = 1.f / std::max(1e-12f, amp * amp);
        const cf32 rot(M_SQRT1_2, -M_SQRT1_2);
        for (int i = 0; i < nData && 2 * (size_t)i + 1 < out.bits.size(); i++) {
            const int k = nk + i;
            const cf32 z = mul(mulConj(y_[k], y_[k - 1]), rot);
            const float r0 = z.imag() * norm, r1 = -z.real() * norm;
            out.rel[2 * (size_t)i] = ((r0 > 0) == (out.bits[2 * (size_t)i] != 0)) ? std::fabs(r0) : 0.f;
            out.rel[2 * (size_t)i + 1] = ((r1 > 0) == (out.bits[2 * (size_t)i + 1] != 0)) ? std::fabs(r1) : 0.f;
        }
    }
    // quality over the unique word and the data
    int ok = 0, cnt = 0;
    double ps = 0, es = 0;
    const float tan22 = 0.40402623f;
    for (int k = kPreambleShort; k < nEnd; k++) {
        const cf32 q = kPoint[quadrant(y_[k])], z = mulConj(y_[k], q);   // z.real() >= 0
        if (std::fabs(z.imag()) <= tan22 * z.real()) ok++;
        cnt++;
        ps += mag(k);
        const float er = y_[k].real() - q.real() * amp, ei = y_[k].imag() - q.imag() * amp;
        es += er * er + ei * ei;
    }
    if (cnt > 0) {
        out.confidence = 100.f * ok / cnt;
        out.snrDb = (float)(10 * std::log10(std::max(1e-12, (double)amp * amp) / std::max(1e-12, es / cnt)));
        out.levelDb = (float)(10 * std::log10(std::max(1e-20, ps / cnt)));
    }
    // the mean carrier over the burst
    out.freqHz = freq2_ + omega * kSymbolRate / (2 * M_PI);
    out.uwTime = ((lock.t + kPreambleShort * sps_) * m2_ * m1_ + delay_) / rate_;
}

} // namespace iridium
} // namespace dect2
