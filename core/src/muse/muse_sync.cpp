// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Line sync: the nine samples of the sync ramp are fitted with level + gain * shape. The gain gives presence and polarity,
// the ramp's middle gives the timing, and the fit residual rejects noise and picture content.
// The search adds eight lines on top of each other, every other one inverted: the sync stays, the noise falls by 9 dB and what repeats
// from line to line cancels. A hard edge between two colours alternates too, because the colour differences take turns, so the fit over
// the folded line takes the whole shape of 11 samples: the sync comes from the middle level and goes back to it. The best places are tried
// in turn; most of the eight syncs must be found one by one to confirm one. Rows 0 and 1 (references and frame pulse) must then come
// in time, or the place is given up and left out of the next searches.

#include "dect2/muse/muse_dsp.h"
#include "dect2/muse/muse_proto.h"
#include "muse_simd.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr int kTaps = 12, kPhases = 256, kAcquireLines = 8, kConfirmLines = 5;
constexpr int kTries = 4, kPulseLines = 2 * kLines + 2, kSeenPulseLines = 8 * kLines, kBarredWindows = 8;
constexpr int kLineSteps = 2 * kCols, kFitReach = 12;   // the search works in half symbols; the fit reaches 10 of them to either side
constexpr float kMinGain = 0.35f, kClearGain = 0.55f, kMaxGain = 1.8f, kMaxResidual = 36.0f;

struct Interp {
    float t[kPhases + 1][kTaps];
    Interp() {
        auto bessel = [](double x) {
            double sum = 1, term = 1;
            for (int k = 1; k < 20; k++) { term *= (x / (2 * k)) * (x / (2 * k)); sum += term; }
            return sum;
        };
        for (int p = 0; p <= kPhases; p++) {
            double acc = 0;
            for (int k = 0; k < kTaps; k++) {
                const double u = k - (kTaps / 2 - 1) - (double)p / kPhases;
                const double s = std::fabs(u) < 1e-9 ? 1.0 : std::sin(3.14159265358979323846 * u) / (3.14159265358979323846 * u);
                const double r = u / (kTaps / 2);
                t[p][k] = (float)(s * bessel(5 * std::sqrt(std::max(0.0, 1 - r * r))) / bessel(5));
                acc += t[p][k];
            }
            for (int k = 0; k < kTaps; k++) t[p][k] = (float)(t[p][k] / acc);
        }
    }
};
const Interp& interp() {
    static const Interp i;
    return i;
}

constexpr double kOne = 4294967296.0;   // a sample in the positions of RxBank::run
int64_t fixed(double t) { return (int64_t)std::floor(t * kOne + 0.5); }

// Adds the lines of the search window up, every other one inverted
DECT2_SIMD_BODY void foldLinesBody(const float* grid, int n, float* sum) {
    for (int i = 0; i < n; i += 8) {
        Vec8f a = {}, u;
        for (int k = 0; k < kAcquireLines; k += 2) {
            load8(u, grid + i + k * kLineSteps); a += u;
            load8(u, grid + i + (k + 1) * kLineSteps); a -= u;
        }
        store8(sum + i, a * (1.0f / kAcquireLines));
    }
}
DECT2_AVX2_DISPATCH(void, foldLines, (const float* grid, int n, float* sum), (grid, n, sum))

// The fit at every half symbol: gain and squared residual. The fold has taken the mean out.
DECT2_SIMD_BODY void fitAllBody(const float* x, float* gain, float* residual2) {
    float norm = 0;
    for (int k = 0; k < kSyncCols; k++) norm += syncShape(k) * syncShape(k);
    x += kFitReach - 2 * kSyncInstant;
    for (int i = 0; i < kLineSteps; i += 8) {
        Vec8f v[kSyncCols], dot = {}, r = {};
        for (int k = 0; k < kSyncCols; k++) { load8(v[k], x + i + 2 * k); dot += v[k] * syncShape(k); }
        dot *= 1 / norm;
        for (int k = 0; k < kSyncCols; k++) { const Vec8f d = v[k] - dot * syncShape(k); r += d * d; }
        store8(gain + i, dot);
        store8(residual2 + i, r * (1.0f / kSyncCols));
    }
}
DECT2_AVX2_DISPATCH(void, fitAll, (const float* x, float* gain, float* residual2), (x, gain, residual2))

} // namespace

void LineSync::configure(double sampleRate) {
    bank_.design(sampleRate);
    sps_ = sampleRate / kSymRate;
    nominal_ = sps_ * kCols;
    // refine() moves at most 1.5 + 3 symbols, the ramp takes 4 more on either side
    reach_ = (int)std::ceil(9 * sps_) + kTaps / 2 + 1;
    near_.assign((size_t)(2 * reach_ + 1), 0.0f);
    grid_.assign((size_t)((kAcquireLines + 1) * kLineSteps), 0.0f);
    reset();
}

void LineSync::reset() {
    locked_ = frameStarted_ = curClear_ = false;
    barred_ = 0;
    restart(0);
    row_ = -1;
    consecutive_ = windowLines_ = windowMissed_ = 0;
    lines_ = missed_ = locks_ = reanchors_ = 0;
    frame_.assign(kFrameSamples, 128.0f);
    line_.assign(kCols, 128.0f);
    prev_[0] = prev_[1] = line_;
}

void LineSync::restart(int64_t gap) {
    barredPos_ -= (double)((int64_t)buf_.size() + gap);
    pos_ = 16 * sps_ + 16 + bank_.half();
    barredPos_ += (double)(size_t)pos_;
    buf_.assign((size_t)pos_, 0.0f);
    period_ = nominal_;
    vain_ = false;
}

double LineSync::periodErrorPpm() const { return locked_ ? (period_ / nominal_ - 1) * 1e6 : 0; }

void LineSync::look(double t) {
    nearFrom_ = (int64_t)t - reach_;
    bank_.run(buf_.data(), nearFrom_ * ((int64_t)1 << 32), (int64_t)1 << 32, (int)near_.size(), near_.data());
}

float LineSync::at(double t) const {
    t -= (double)nearFrom_;
    const int i = (int)t, p = (int)((t - i) * kPhases + 0.5);
    const float* s = near_.data() + i - (kTaps / 2 - 1);
    const float* c = interp().t[p];
    float acc[4] = {};
    for (int k = 0; k < kTaps; k += 4)
        for (int j = 0; j < 4; j++) acc[j] += c[k + j] * s[k + j];
    return (acc[0] + acc[1]) + (acc[2] + acc[3]);
}

LineSync::Edge LineSync::measure(double t) const {
    float x[9], mean = 0, dot = 0, norm = 0;
    for (int k = 0; k < 9; k++) { x[k] = at(t + (k - 4) * sps_); mean += x[k]; }
    mean /= 9;
    for (int k = 0; k < 9; k++) { const float s = syncShape(k + 1); dot += (x[k] - mean) * s; norm += s * s; }
    Edge e;
    e.mid = mean;
    e.gain = dot / norm;
    float r = 0;
    for (int k = 0; k < 9; k++) { const float d = x[k] - mean - e.gain * syncShape(k + 1); r += d * d; }
    e.residual = std::sqrt(r / 9);
    return e;
}

double LineSync::refine(double t, Edge& e) const {
    for (int it = 0; it < 3; it++) {
        e = measure(t);
        if (std::fabs(e.gain) < 0.1f) break;
        float err = 0;
        for (int k = -1; k <= 1; k++) err += at(t + k * sps_) - e.mid - e.gain * 30.0f * (float)k;
        const double d = err / 3 / (30.0f * e.gain);   // symbols late
        t -= std::clamp(d, -1.0, 1.0) * sps_;
    }
    e = measure(t);
    return t;
}

bool LineSync::acquire() {
    const double need = pos_ + (kAcquireLines + 2) * nominal_ + 16 * sps_ + 8 + bank_.half();
    if (need >= (double)buf_.size()) return false;
    const double from = pos_ + 8 * sps_;   // of the first candidate
    const int fold = kLineSteps + 2 * kFitReach;
    bank_.run(buf_.data(), fixed(from - kFitReach * 0.5 * sps_), fixed(0.5 * sps_), (kAcquireLines - 1) * kLineSteps + fold, grid_.data());
    float sum[kLineSteps + 2 * kFitReach], gain[kLineSteps], residual2[kLineSteps];
    foldLines(grid_.data(), fold, sum);
    fitAll(sum, gain, residual2);
    float score[kLineSteps];
    for (int i = 0; i < kLineSteps; i++) {
        const float g = std::fabs(gain[i]);
        score[i] = g > kMaxGain || residual2[i] > kMaxResidual * kMaxResidual ? 0 : std::min(g, 1.0f) - std::sqrt(residual2[i]) / (float)kSyncStep;
        if (barred_ > 0 && std::fabs(std::remainder(from + i * 0.5 * sps_ - barredPos_, barredPeriod_)) < 4 * sps_) score[i] = 0;
    }
    if (barred_ > 0) barred_--;
    double n = 0, sk = 0, st = 0, skk = 0, skt = 0;
    for (int tries = 0; tries < kTries && n < kConfirmLines; tries++) {
        const int at = (int)(std::max_element(score, score + kLineSteps) - score);
        if (score[at] <= 0.5f) break;
        const int sign = gain[at] >= 0 ? 1 : -1;
        n = sk = st = skk = skt = 0;
        for (int k = 0; k < kAcquireLines; k++) {
            const double wanted = from + (at + k * kLineSteps) * 0.5 * sps_;
            look(wanted);
            Edge e;
            const double t = refine(wanted, e);
            const float g = e.gain * (float)((k & 1) ? -sign : sign);
            if (g < kMinGain || g > kMaxGain || e.residual > kMaxResidual || std::fabs(t - wanted) > 2.5 * sps_) continue;
            n++; sk += k; st += t; skk += (double)k * k; skt += k * t;
        }
        curSign_ = sign;
        std::fill(score + std::max(0, at - 2 * kSyncInstant), score + std::min(kLineSteps, at + 2 * kSyncInstant + 1), 0.0f);
    }
    if (n < kConfirmLines) {
        vain_ = true;
        pos_ += kAcquireLines * nominal_;
        return true;
    }
    period_ = std::clamp((n * skt - sk * st) / (n * skk - sk * sk), nominal_ * 0.998, nominal_ * 1.002);
    pos_ = (st - period_ * sk) / n;
    locked_ = true;
    vain_ = false;
    curClear_ = false;
    row_ = -1;
    frameStarted_ = false;
    consecutive_ = windowLines_ = windowMissed_ = 0;
    sincePulse_ = 0;
    pulseSeen_ = false;
    curGain_ = prevGain_ = 0;
    locks_++;
    return true;
}

// line_ is row 1 and the line before it row 0: the references and the pulse stand between the right columns, behind a sync
bool LineSync::atPulse() const {
    if (prevGain_ - curGain_ < 2 * kMinGain) return false;
    auto step = [&](int a, int b) {
        float sum = 0;
        for (int c = a; c < b; c++) sum += prev_[1][(size_t)c] - line_[(size_t)c];
        return sum / (float)(b - a);
    };
    const float low = std::min(step(kRefFrom, kRefTo), step(kPulseFrom, kPulseTo));
    return low > 223 * kMinGain && step(kRefTo + 4, kPulseFrom - 4) < 0.5f * low;
}

void LineSync::putLine(double from, double to) {
    const double step = (to - from) / kCols;
    bank_.run(buf_.data(), fixed(from - kSyncInstant * step), fixed(step), kCols, line_.data());
    for (float& v : line_) v += 128.0f;
    if (row_ >= 0) {
        if (row_ == 0) frameStarted_ = true;
        std::memcpy(frame_.data() + (size_t)row_ * kCols, line_.data(), kCols * sizeof(float));
        if (row_ == kLines - 1 && frameStarted_) {
            frameStarted_ = false;
            if (onFrame) onFrame(frame_.data());
        }
    }
    sincePulse_++;
    if (atPulse()) { sincePulse_ = 0; pulseSeen_ = true; barred_ = 0; }
    prev_[0].swap(prev_[1]);
    prev_[1] = line_;
}

bool LineSync::track() {
    const double predicted = pos_ + period_;
    if (predicted + 16 * sps_ + 8 + bank_.half() >= (double)buf_.size()) return false;
    look(predicted);
    double start = predicted;
    float top = -1;
    for (int k = -2; k <= 2; k++) {
        const double t = predicted + k * 0.75 * sps_;
        const Edge e = measure(t);
        const float score = std::fabs(e.gain) - e.residual / (float)kSyncStep;
        if (score > top) { top = score; start = t; }
    }
    Edge e;
    const double t = refine(start, e);
    const float g = std::fabs(e.gain);
    const bool found = g >= kMinGain && g <= kMaxGain && e.residual <= kMaxResidual && std::fabs(t - predicted) <= 2.5 * sps_;
    const double err = found ? t - predicted : 0;
    const double next = predicted + 0.5 * err;
    period_ = std::clamp(period_ + 0.03 * err, nominal_ * 0.998, nominal_ * 1.002);

    putLine(pos_, next);
    pos_ = next;

    const int sign = found ? (e.gain > 0 ? 1 : -1) : -curSign_;
    const bool clear = found && g > kClearGain;
    int row = row_ < 0 ? -1 : (row_ + 1) % kLines;
    // the one pair of equal polarity: this line is row 2
    if (clear && curClear_ && sign < 0 && curSign_ < 0 && row != 2) {
        if (row >= 0) reanchors_++;
        row = 2;
        std::memcpy(frame_.data(), prev_[0].data(), kCols * sizeof(float));
        std::memcpy(frame_.data() + kCols, prev_[1].data(), kCols * sizeof(float));
        frameStarted_ = true;
    }
    row_ = row;
    curSign_ = sign;
    curClear_ = clear;
    prevGain_ = curGain_;
    curGain_ = e.gain;

    lines_++;
    windowLines_++;
    if (found) consecutive_ = 0;
    else { missed_++; consecutive_++; windowMissed_++; }
    if (consecutive_ > 64 || windowMissed_ > 96 || sincePulse_ > (pulseSeen_ ? kSeenPulseLines : kPulseLines)) {   // a place that had a pulse is the real one: damaged pulses do not cost it soon
        if (!pulseSeen_ && sincePulse_ > kPulseLines) {   // not after a fade: that place may be the real one
            barred_ = kBarredWindows; barredPos_ = pos_; barredPeriod_ = period_;
        }
        locked_ = false;
        row_ = -1;
        frameStarted_ = false;
        if (onLoss) onLoss();
    }
    if (windowLines_ >= 128) windowLines_ = windowMissed_ = 0;
    return true;
}

void LineSync::feed(const float* x, size_t n) {
    buf_.insert(buf_.end(), x, x + n);
    while (locked_ ? track() : !vain_ && acquire()) {}
}

void LineSync::endBlock() {
    const int64_t drop = (int64_t)pos_ - (int64_t)(16 * sps_) - 16 - bank_.half();
    if (drop > 0) {
        buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)std::min<int64_t>(drop, (int64_t)buf_.size()));
        pos_ -= (double)drop;
        barredPos_ -= (double)drop;
    }
}

} // namespace dect2::muse
