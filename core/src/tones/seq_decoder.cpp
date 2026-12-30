// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Five-tone sequential decoder: see seq_decoder.h. The detection is the one of the Tones mode (Goertzel filters over 16 ms windows every 8 ms,
// two-hop confirmation of a change).
#include "dect2/tones/seq_decoder.h"
#include "dect2/tones/tones_proto.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

namespace {
constexpr double kRate = 8000.0;
constexpr int kN = 128, kHop = 64, kRingN = 256;
constexpr double kSameHz = 22.0;        // tones of different plans closer than this are one tone on the air; within a plan they are 58 Hz and more apart
constexpr double kMinFit = 0.8;         // a plan's tone holds this share of the best tone's energy: about 16 Hz off
constexpr double kMinFitShort = 0.92;   // the same for a call of three or four tones, which chance makes more often: about 10 Hz off
constexpr size_t kMaxTones = 64;
double goertzel(const float* x, int n, double f) {
    const double coeff = 2 * std::cos(2 * dect2::math::kPi * f / kRate);
    double s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) { const double s0 = x[i] + coeff * s1 - s2; s2 = s1; s1 = s0; }
    return s1 * s1 + s2 * s2 - coeff * s1 * s2;
}
} // namespace

SeqToneDecoder::SeqToneDecoder()
    : ring_(kRingN, 0.f), level_(tones::seqPool().size()), curSum_(level_.size()), pendSum_(level_.size()) {}

void SeqToneDecoder::reset() {
    std::fill(ring_.begin(), ring_.end(), 0.f);
    n_ = 0; segs_.clear(); cur_ = -1; run_ = 0; pend_ = -2; pendRun_ = 0; silent_ = 0;
}

void SeqToneDecoder::feed(const float* x, size_t n, bool blocked) {
    for (size_t i = 0; i < n; i++) {
        ring_[(size_t)n_ & (kRingN - 1)] = x[i];
        n_++;
        if (n_ >= kN && n_ % kHop == 0) hop(blocked);
    }
}

void SeqToneDecoder::hop(bool blocked) {
    const std::vector<double>& pool = tones::seqPool();
    float win[kN];
    for (int i = 0; i < kN; i++) win[i] = ring_[(size_t)(n_ - kN + i) & (kRingN - 1)];
    // the mean goes first: a carrier offset or a discriminator offset is a DC term that would load every filter
    double mean = 0;
    for (float v : win) mean += v;
    mean /= kN;
    double e = 0;
    for (float& v : win) { v = (float)(v - mean); e += (double)v * v; }
    int cand = -1;
    if (!blocked && e / kN >= 30.0 * 30.0) {
        const double nf = 2.0 / kN;
        double bp = 0;
        for (size_t i = 0; i < pool.size(); i++) {
            const double f = nf * goertzel(win, kN, pool[i]) / e;
            level_[i] = f;
            if (f > bp) { bp = f; cand = (int)i; }
        }
        if (bp < 0.55) cand = -1;
    }
    // The plans' tones lie a few Hz apart (1160 of ZVEI, 1164 of EIA), closer than one window can tell: they count as the same tone here, and
    // close() picks each plan's symbol from the levels averaged over the whole tone.
    auto same = [&](int a, int b) { return a == b || (a >= 0 && b >= 0 && std::fabs(pool[(size_t)a] - pool[(size_t)b]) < kSameHz); };
    auto add = [&](std::vector<double>& sum) { if (cand >= 0) for (size_t i = 0; i < sum.size(); i++) sum[i] += level_[i]; };
    if (same(cand, cur_)) { run_++; add(curSum_); pend_ = -2; pendRun_ = 0; }
    else if (same(cand, pend_)) {
        add(pendSum_);
        if (++pendRun_ >= 2) {
            if (cur_ >= 0 && run_ >= 2 && run_ <= 40) {
                for (double& v : curSum_) v /= run_;
                segs_.push_back({curSum_, run_ * 1000 * kHop / (int)kRate + 8});
            }
            cur_ = cand; run_ = pendRun_; pend_ = -2; pendRun_ = 0;
            curSum_ = pendSum_;
            silent_ = 0;
        }
    } else {
        pend_ = cand; pendRun_ = 1;
        std::fill(pendSum_.begin(), pendSum_.end(), 0.0);
        add(pendSum_);
    }
    if (run_ > 40) segs_.clear();          // a tone of 0.3 s and more is no sequential tone
    if (cur_ < 0) silent_++; else silent_ = 0;
    if (!segs_.empty() && cur_ < 0 && silent_ * kHop * 1000 / (int)kRate > 160) close();
    else if (segs_.size() > kMaxTones) segs_.clear();
}

void SeqToneDecoder::close() {
    std::vector<Seg> s;
    s.swap(segs_);
    if (s.size() < 3) return;
    const std::vector<double>& pool = tones::seqPool();
    std::vector<int> dw;
    for (const Seg& g : s) dw.push_back(g.dwellMs);
    std::sort(dw.begin(), dw.end());
    const int med = dw[dw.size() / 2];
    // a coder sends all tones equally long (the first and the last may be stretched): notes and speech do not
    // two calls without a gap, the second starting on the first one's last tone: one tone of double length inside the sequence
    auto twice = [&](size_t i) { return i >= 3 && i + 3 < s.size() && s[i].dwellMs * 2 >= med * 3; };
    int uneven = 0;
    for (size_t i = 1; i + 1 < s.size(); i++)
        if (std::abs(s[i].dwellMs - (twice(i) ? 2 : 1) * med) > med * 3 / 10 + 8) uneven++;
    if (uneven * 5 > (int)s.size()) { rejected_++; return; }
    const bool isShort = s.size() < 5;      // too few tones to believe a group tone
    struct Cand { int set; std::string digits, raw; double misfit; int group; };
    std::vector<Cand> c;
    for (int si = 0; si < tones::kSeqSetN; si++) {
        const tones::SeqSet& st = tones::kSeqSets[si];
        Cand k{si, "", "", 0, 0};
        char prev = '?';
        bool all = true;
        for (size_t gi = 0; gi < s.size() && all; gi++) {
            const Seg& g = s[gi];
            char sym = 0;
            double lv = 0, top = 0;
            for (double v : g.level) top = std::max(top, v);
            for (char q : std::string(isShort ? "0123456789E" : "0123456789EABCD")) {
                const size_t i = (size_t)(std::lower_bound(pool.begin(), pool.end(), tones::seqToneHz(st, q)) - pool.begin());
                if (g.level[i] > lv) { lv = g.level[i]; sym = q; }
            }
            if (lv < (isShort ? kMinFitShort : kMinFit) * top) { all = false; break; }
            k.misfit += (1 - lv / top) / (double)s.size();
            if (sym >= 'A' && sym <= 'D') k.group++;
            if (sym != 'E') prev = sym;
            for (int n = twice(gi) ? 2 : 1; n > 0; n--) { k.digits += prev; k.raw += sym; }
        }
        if (all) c.push_back(std::move(k));
    }
    if (c.empty()) { rejected_++; return; }
    // CCIR (100 ms) and EEA (40 ms) share their tones: the tone length decides; the others by how well the tones sit on the plan and by closeness to
    // their usual length. A reading with group tones gives way to one without: 970 Hz is ZVEI2's repeat tone and ZVEI1's C.
    auto score = [&](const Cand& k) {
        return std::fabs((double)med - tones::kSeqSets[k.set].toneMs) + 1000 * k.misfit + 100 * k.group + 0.01 * k.set;
    };
    std::sort(c.begin(), c.end(), [&](const Cand& a, const Cand& b) { return score(a) < score(b); });
    SeqCall out;
    for (size_t i = 1; i < c.size(); i++) if (c[i].group <= c[0].group) out.alsoFits += (out.alsoFits.empty() ? "" : ", ") + std::string(tones::kSeqSets[c[i].set].name);
    out.digits = c[0].digits;
    out.raw = c[0].raw;
    out.standard = tones::kSeqSets[c[0].set].name;
    out.tones = (int)c[0].raw.size();
    out.toneMs = med;
    out.endSec = (double)n_ / kRate;
    if (cb_) cb_(out);
}

} // namespace dect2
