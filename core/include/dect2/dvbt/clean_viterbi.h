// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The convolutional code (171, 133) of DVB-T and ISDB-T, decoded with little work where the signal is good. From a known encoder state every
// received bit gives the next data bit, and where both bits of a step were sent the second one is a check. A path that agrees with every
// received sign has the largest metric a path can have, so it is what the Viterbi decoder would find. Only around a check that fails does the
// exact Viterbi decoder run: from `back` steps before it, where the state is still certain, to a place from which the walk goes on. Where
// errors follow each other closely the stretches grow, so that the overlaps stay a small part of the work.
#pragma once
#include "dvbt.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <vector>

namespace dect2 {
namespace dvbt {

class CleanViterbi {
public:
    void reset() { state_ = -1; stretch_ = kShort; }
    // soft: pairs as Viterbi::decode takes them (> 0 is a 0 bit, 0 was not sent). Decides the steps from .. to - 1 of `steps` (one bit per byte,
    // out[0] is step `from`); the steps outside help the decision. The next call goes on at step `to` of this one.
    // rate: as in Viterbi::depuncture (0: 1/2 .. 4: 7/8), how often a check comes. metric: the agreement of the decided path with the soft values.
    void decode(const std::vector<int8_t>& soft, size_t from, size_t to, int rate, std::vector<uint8_t>& out, long* metric = nullptr) {
        const size_t steps = soft.size() / 2, back = rate <= 2 ? 128 : 256;   // rate 3/4 has a check in 3 steps, 7/8 one in 7; each sees an error half the time
        out.resize(to > from ? to - from : 0);
        if (to <= from) return;
        long against = 0;
        walked_.resize(steps);
        size_t i = from;
        int s = state_;
        while (i < to) {
            size_t good = i, fail = i;
            if (s >= 0) {
                fail = walk(soft.data(), i, steps, s);
                good = fail == steps ? to : std::min(to, fail > i + back ? fail - back : i);
                std::copy(walked_.begin() + (ptrdiff_t)i, walked_.begin() + (ptrdiff_t)good, out.begin() + (ptrdiff_t)(i - from));
                for (size_t k = std::max(i, good - std::min(good, (size_t)6)); k < good; k++) s = (walked_[k] << 5) | (s >> 1);
                stretch_ = good > i + kLong ? kShort : std::min(kMost, 2 * stretch_);
            }
            if (good >= to) { i = to; break; }
            // the exact decoder: behind steps that force the known state, or from as far back as there is
            const size_t end = std::min(to, fail + stretch_), hi = std::min(steps, end + kTail), lo = s >= 0 ? good : good - std::min(good, kTail);
            part_.clear();
            if (s >= 0) force(s);
            const size_t lead = part_.size() / 2 + (good - lo);
            part_.insert(part_.end(), soft.begin() + (ptrdiff_t)(2 * lo), soft.begin() + (ptrdiff_t)(2 * hi));
            Viterbi::decode(part_, dec_, 1);   // in this thread: waking others for such short stretches costs a third more
            const uint8_t* const d = dec_.data() + lead;
            const int before = s;
            s = 0;
            for (size_t k = 1; k <= 6; k++) if (lead + (end - good) >= k) s |= dec_[lead + (end - good) - k] << (6 - k);
            for (size_t k = good; k < end; k++) out[k - from] = d[k - good];
            if (metric) against += disagreement(soft.data(), good, end, d, before);
            i = end;
        }
        state_ = s;
        if (metric) {
            long sum = 0;
            for (size_t k = 2 * from; k < 2 * to; k += 128) {   // (in 16 bits: 128 values of at most 128)
                const size_t e = std::min(2 * to, k + 128);
                uint16_t part = 0;
                for (size_t j = k; j < e; j++) part = (uint16_t)(part + (soft[j] < 0 ? -soft[j] : soft[j]));
                sum += part;
            }
            *metric = sum - 2 * against;   // (a walk agrees with every sign)
        }
    }

private:
    static constexpr size_t kShort = 64, kLong = 2048, kMost = 65536, kTail = 192, kForce = 24;
    static const uint8_t* parity() {   // of the six bits before: bit 0 for the first output, bit 1 for the second
        static const struct Tab {
            uint8_t v[64];
            Tab() { for (unsigned s = 0; s < 64; s++) { unsigned x = s & 0x39, y = s & 0x1B; for (int sh : {4, 2, 1}) { x ^= x >> sh; y ^= y >> sh; } v[s] = (uint8_t)((x & 1) | (y & 1) << 1); } }
        } t;
        return t.v;
    }
    // hard decisions from step i on in state s; returns the step whose check fails, or `steps`
    size_t walk(const int8_t* soft, size_t i, size_t steps, int s) {
        const uint8_t* const par = parity();
        uint8_t* const w = walked_.data();
        unsigned st = (unsigned)s;
        for (; i < steps; i++) {
            const int a = soft[2 * i], b = soft[2 * i + 1];
            const unsigned p = par[st], ux = (unsigned)(a < 0) ^ (p & 1), uy = (unsigned)(b < 0) ^ (p >> 1);
            const unsigned u = a != 0 ? ux : uy;
            if (((a != 0) & (b != 0)) ? ux != uy : (a | b) == 0) return i;
            w[i] = (uint8_t)u;
            st = (u << 5) | (st >> 1);
        }
        return steps;
    }
    // the soft values that the bits d of the steps a .. b - 1 contradict; s: the state before, -1 not known
    static long disagreement(const int8_t* soft, size_t a, size_t b, const uint8_t* d, int s) {
        const uint8_t* const par = parity();
        const size_t n = b - a;
        soft += 2 * a;
        unsigned st = s >= 0 ? (unsigned)s : 0;
        long sum = 0;
        for (size_t k = 0; k < std::min(n, (size_t)6); k++) {
            const unsigned u = d[k], p = par[st] ^ (u ? 3u : 0u);
            if (s >= 0) {
                const int x = p & 1 ? -soft[2 * k] : soft[2 * k], y = p & 2 ? -soft[2 * k + 1] : soft[2 * k + 1];
                sum += (x < 0 ? -x : 0) + (y < 0 ? -y : 0);
            }
            st = (u << 5) | (st >> 1);
        }
        // from here on the six bits before are bits of d: both outputs without the state, many steps at once
        for (size_t k = 6; k < n; k += 64) {   // (in 16 bits: 128 values of at most 128)
            const size_t e = std::min(n, k + 64);
            uint16_t part = 0;
            for (size_t j = k; j < e; j++) {
                const int both = d[j] ^ d[j - 2] ^ d[j - 3] ^ d[j - 6], x = both ^ d[j - 1], y = both ^ d[j - 5];
                const int p = soft[2 * j], q = soft[2 * j + 1], px = (p ^ -x) + x, qy = (q ^ -y) + y;   // the sign turned where the bit is 1
                part = (uint16_t)(part + (px < 0 ? -px : 0) + (qy < 0 ? -qy : 0));
            }
            sum += part;
        }
        return sum;
    }
    // strong soft values of a path that ends in state s
    void force(int s) {
        const uint8_t* const par = parity();
        unsigned st = 0;
        for (size_t k = 0; k < kForce; k++) {
            const unsigned u = k + 6 < kForce ? 0u : ((unsigned)s >> (k + 6 - kForce)) & 1u, p = par[st] ^ (u ? 3u : 0u);
            part_.push_back(p & 1 ? -127 : 127); part_.push_back(p & 2 ? -127 : 127);
            st = (u << 5) | (st >> 1);
        }
    }
    int state_ = -1;               // of the encoder before the next step to decide: the last six bits, the newest at the top; -1 not known
    size_t stretch_ = kShort;
    std::vector<int8_t> part_;
    std::vector<uint8_t> walked_, dec_;
};

} // namespace dvbt
} // namespace dect2
