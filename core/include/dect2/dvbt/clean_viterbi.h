// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The convolutional code (171, 133) of DVB-T and ISDB-T, decoded with little work where the signal is good. From a known encoder state every
// received bit gives the next data bit, and where both bits of a step were sent the second one is a check. A path that agrees with every
// received sign has the largest metric a path can have, so it is what the Viterbi decoder would find. Only around a check that fails does the
// exact Viterbi decoder run: from `back` steps before it, where the state is still certain, to a place from which the walk goes on. Where
// errors follow each other closely the stretches grow, so that the overlaps stay a small part of the work.
//
// The walk takes 24 received signs at a time, whole periods of the puncturing at every rate. Data bits and checks are sums (modulo 2) of
// received bits and of the state before, so four small tables give all of them at once.
#pragma once
#include "dvbt.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace dect2 {
namespace dvbt {

class CleanViterbi {
public:
    void reset() { state_ = -1; stretch_ = kShort; }
    // For a receiver whose worse blocks are too much for one thread: long stretches of the exact decoder are shared out among `threads`, and with
    // fast8 they take the 8-bit decoder where there is one (the soft values must then be within +-fecp::kViterbi8Max). Without this call: one
    // thread and the exact decoder.
    void shareLong(int threads, bool fast8) { threads_ = threads; fast8_ = fast8; }
    static int period(int rate) { static const int k[5] = {1, 2, 3, 5, 7}; return k[rate]; }   // steps of a puncturing period; it sends one value more
    static size_t valueOf(int rate, size_t step) {   // how many values are sent before a step, counted from the start of a puncturing period
        const size_t k = (size_t)period(rate), j = step % k;
        size_t v = step / k * (k + 1);
        for (size_t i = 0; i < j; i++) v += pattern(rate, (int)i) == 3 ? 2 : 1;
        return v;
    }
    // q: n received soft values in the order they were sent (> 0 is a 0 bit, 0 tells nothing), from the start of a puncturing period on.
    // Decides the steps from .. to - 1; the steps outside help the decision. The next call goes on at step `to` of this one.
    // rate: as in Viterbi::depuncture (0: 1/2 .. 4: 7/8). out: the bits, eight in a byte, the first one at the top (the last byte is filled
    // up with zeros). metric: the agreement of the decided path with the soft values.
    void decode(const int8_t* q, size_t n, int rate, size_t from, size_t to, std::vector<uint8_t>& out, long* metric = nullptr) {
        q_ = q; n_ = n; rate_ = rate;
        steps_ = n / (size_t)(period(rate) + 1) * (size_t)period(rate);
        to = std::min(to, steps_);
        out.clear();
        if (to <= from) return;
        const size_t back = rate <= 2 ? 128 : 256;   // rate 3/4 has a check in 3 steps, 7/8 one in 7; each sees an error half the time
        long agree = 0;      // of the decided path with the soft values
        packSigns();
        bits_.resize(steps_ / 8 + 16);
        size_t i = from;
        int s = state_;
        while (i < to) {
            size_t good = i;
            size_t fail = i;
            if (s >= 0) {
                fail = walk(i, (unsigned)s);
                good = fail == steps_ ? to : std::min(to, fail > i + back ? fail - back : i);
                for (size_t k = std::max(i, good - std::min(good, (size_t)6)); k < good; k++) s = ((s << 1) | (bits_[k >> 3] >> (7 - (k & 7)) & 1)) & 63;
                stretch_ = good > i + kLong ? kShort : std::min(threads_ > 1 ? kMostShared : kMost, 2 * stretch_);
            }
            if (metric) agree += total(q + valueOf(i), valueOf(good) - valueOf(i));   // (a walk agrees with every sign)
            if (good >= to) break;
            // the exact decoder: behind steps that force the known state, or from as far back as there is
            const size_t end = std::min(to, fail + stretch_), hi = std::min(steps_, end + kTail), lo = s >= 0 ? good : good - std::min(good, kTail);
            const size_t head = s >= 0 ? 2 * kForce : 0, lead = head / 2 + (good - lo);
            part_.resize(head + 2 * (hi - lo) + 32);   // (not cleared first: that would fill all of it with zeros every time)
            if (s >= 0) force(s, part_.data());
            const size_t a = valueOf(lo);
            part_.resize(head + Viterbi::spread(q + a, valueOf(hi) - a, rate, (int)(lo % (size_t)period(rate)), part_.data() + head));
            // (in this thread where waking others costs more than the stretch; the 8-bit decoder gains from two pieces on, which it takes together)
            long m = 0;
            Viterbi::decode(part_, dec_, hi - lo >= kShare ? threads_ : 1, &m, fast8_ && hi - lo > kPiece);
            const uint8_t* const d = dec_.data() + lead;
            const int before = s;
            s = 0;
            for (size_t k = 1; k <= 6; k++) if (lead + (end - good) >= k) s |= dec_[lead + (end - good) - k] << (k - 1);
            pack(d, good, end);
            if (metric && end - good < kPiece) agree += total(q + valueOf(good), valueOf(end) - valueOf(good)) - 2 * disagreement(part_.data() + 2 * lead, end - good, d, before);
            else if (metric) {
                // The sum over so many steps tells the same as the decoder's own metric, which costs nothing. It is of all the steps the decoder
                // went through: the overlaps of its pieces count twice, and the steps that force the state agree with all their strength.
                const size_t all = part_.size() / 2, pieces = (all + kPiece - 1) / kPiece, through = all - head / 2 + (pieces - 1) * 2 * 192;
                agree += (long)((double)(m - (long)head * forced()) * (double)(end - good) / (double)through);
            }
            i = end;
        }
        state_ = s;
        const size_t len = to - from, first = from >> 3;
        const unsigned sh = (unsigned)(from & 7);
        out.resize((len + 7) / 8);
        if (!sh) std::copy(bits_.begin() + (ptrdiff_t)first, bits_.begin() + (ptrdiff_t)(first + out.size()), out.begin());
        else for (size_t k = 0; k < out.size(); k++) out[k] = (uint8_t)(bits_[first + k] << sh | bits_[first + k + 1] >> (8 - sh));
        if (len & 7) out.back() = (uint8_t)(out.back() & (0xFF00u >> (len & 7)));
        if (metric) *metric = agree;
    }

private:
    // (kPiece: the pieces that Viterbi::decode cuts its steps into, with 192 more on each side)
    static constexpr size_t kShort = 64, kLong = 2048, kMost = 65536, kTail = 192, kForce = 24, kPiece = 16384, kShare = 2 * kPiece, kMostShared = (size_t)1 << 20;
    static int pattern(int rate, int j) {   // what step j of a period sends: bit 0 the first output, bit 1 the second
        static const uint8_t p[5][7] = {{3, 0, 0, 0, 0, 0, 0}, {3, 2, 0, 0, 0, 0, 0}, {3, 2, 1, 0, 0, 0, 0}, {3, 2, 1, 2, 1, 0, 0}, {3, 2, 2, 2, 1, 2, 1}};
        return p[rate][j];
    }
    static const uint8_t* parity() {   // of the six bits before (the newest at the bottom): bit 0 for the first output, bit 1 for the second
        static const struct Tab {
            uint8_t v[64];
            Tab() { for (unsigned s = 0; s < 64; s++) { unsigned x = s & 0x27, y = s & 0x36; for (int sh : {4, 2, 1}) { x ^= x >> sh; y ^= y >> sh; } v[s] = (uint8_t)((x & 1) | (y & 1) << 1); } }
        } t;
        return t.v;
    }
    // 24 received signs: the data bits at the bottom, the last one lowest, and above them the checks (0 where the received bits agree)
    struct Chunk { uint32_t of[3][256], state[64]; };
    static const Chunk& chunk(int rate) {
        static const struct All {
            Chunk c[5];
            static uint32_t run(int rate, uint32_t signs, unsigned st) {
                uint32_t u = 0, checks = 0;
                int steps = 0, at = 0;
                while (at < 24) for (int j = 0; j < period(rate); j++, steps++) {
                    const int pat = pattern(rate, j);
                    const unsigned p = parity()[st];
                    unsigned x = 0, y = 0;
                    if (pat & 1) x = (signs >> at++ & 1) ^ (p & 1);
                    if (pat & 2) y = (signs >> at++ & 1) ^ (p >> 1);
                    if (pat == 3) checks = checks << 1 | (x ^ y);
                    const unsigned b = pat & 1 ? x : y;
                    u = u << 1 | b;
                    st = (st << 1 | b) & 63;
                }
                return u | checks << steps;
            }
            All() {
                for (int r = 0; r < 5; r++) {
                    for (int b = 0; b < 3; b++) for (uint32_t v = 0; v < 256; v++) c[r].of[b][v] = run(r, v << (8 * b), 0);
                    for (unsigned s = 0; s < 64; s++) c[r].state[s] = run(r, 0, s);
                }
            }
        } all;
        return all.c[rate];
    }
    // bits into bytes from bit `at` on, the first at the top; the bits before it stay, the rest of the last byte becomes zeros
    struct Writer {
        uint8_t* p; uint64_t acc; int fill;
        Writer(uint8_t* bytes, size_t at) : p(bytes + (at >> 3)), acc((at & 7) ? (uint64_t)(*p >> (8 - (at & 7))) : 0), fill((int)(at & 7)) {}
        void put(uint32_t v, int n) {   // n <= 24
            acc = acc << n | v; fill += n;
            if (fill >= 32) {
                fill -= 32;
                const uint32_t w = (uint32_t)(acc >> fill);
                p[0] = (uint8_t)(w >> 24); p[1] = (uint8_t)(w >> 16); p[2] = (uint8_t)(w >> 8); p[3] = (uint8_t)w;
                p += 4;
            }
        }
        void close() {
            for (; fill >= 8; fill -= 8) *p++ = (uint8_t)(acc >> (fill - 8));
            if (fill > 0) *p = (uint8_t)(acc << (8 - fill));
        }
    };
    // decided bits, one to a byte, into bits_ as its bits from .. to - 1; the bits before them stay, the rest of the last byte becomes zeros
    void pack(const uint8_t* d, size_t from, size_t to) {
        const size_t whole = std::min(to, (from + 7) / 8 * 8), bytes = (to - whole) / 8;
        Writer w(bits_.data(), from);
        for (size_t k = from; k < whole; k++) w.put(*d++, 1);
        w.close();
        uint8_t* const o = bits_.data() + whole / 8;
        for (size_t k = 0; k < bytes; k++) {
            uint64_t x;
            std::memcpy(&x, d + 8 * k, 8);
            o[k] = (uint8_t)((x * 0x8040201008040201ull) >> 56);   // the product brings the eight bits together at the top
        }
        Writer v(bits_.data(), whole + 8 * bytes);
        for (size_t k = 8 * bytes; k < to - whole; k++) v.put(d[k], 1);
        v.close();
    }
    size_t valueOf(size_t step) const { return valueOf(rate_, step); }   // where the values of a step begin in q
    // neg_, zero_: a bit per received value, the first at the bottom of byte 0
    void packSigns() {
        neg_.resize(n_ / 8 + 8); zero_.resize(n_ / 8 + 8);
        size_t i = 0;
#if defined(__ARM_NEON) && defined(__aarch64__)
        const uint8x16_t w = vreinterpretq_u8_u64(vdupq_n_u64(0x8040201008040201ull));
        auto mask = [&](uint8x16_t a, uint8x16_t b, uint8x16_t c, uint8x16_t d) {
            return vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(vpaddq_u8(vpaddq_u8(vandq_u8(a, w), vandq_u8(b, w)), vpaddq_u8(vandq_u8(c, w), vandq_u8(d, w))), vdupq_n_u8(0))), 0);
        };
        for (; i + 64 <= n_; i += 64) {
            const int8x16_t a = vld1q_s8(q_ + i), b = vld1q_s8(q_ + i + 16), c = vld1q_s8(q_ + i + 32), d = vld1q_s8(q_ + i + 48);
            const uint64_t s = mask(vcltzq_s8(a), vcltzq_s8(b), vcltzq_s8(c), vcltzq_s8(d)), z = mask(vceqzq_s8(a), vceqzq_s8(b), vceqzq_s8(c), vceqzq_s8(d));
            std::memcpy(&neg_[i / 8], &s, 8); std::memcpy(&zero_[i / 8], &z, 8);
        }
#elif defined(__SSE2__)
        for (; i + 16 <= n_; i += 16) {
            const __m128i a = _mm_loadu_si128((const __m128i*)(q_ + i));
            const uint16_t s = (uint16_t)_mm_movemask_epi8(a), z = (uint16_t)_mm_movemask_epi8(_mm_cmpeq_epi8(a, _mm_setzero_si128()));
            std::memcpy(&neg_[i / 8], &s, 2); std::memcpy(&zero_[i / 8], &z, 2);
        }
#endif
        for (; i < n_; i += 8) {
            unsigned s = 0, z = 0;
            for (size_t j = i; j < std::min(n_, i + 8); j++) { s |= (unsigned)(q_[j] < 0) << (j - i); z |= (unsigned)(q_[j] == 0) << (j - i); }
            neg_[i / 8] = (uint8_t)s; zero_[i / 8] = (uint8_t)z;
        }
    }
    // step by step up to step e; false: the check of step i failed (i, st and w stand before it)
    bool walkSteps(size_t& i, size_t e, unsigned& st, Writer& w) const {
        const uint8_t* const par = parity();
        const int k = period(rate_);
        int j = (int)(i % (size_t)k);
        for (const int8_t* v = q_ + valueOf(i); i < e; i++) {
            const int pat = pattern(rate_, j), a = pat & 1 ? *v++ : 0, b = pat & 2 ? *v++ : 0;
            const unsigned p = par[st], ux = (unsigned)(a < 0) ^ (p & 1), uy = (unsigned)(b < 0) ^ (p >> 1);
            if (((a != 0) & (b != 0)) ? ux != uy : (a | b) == 0) return false;
            const unsigned u = a != 0 ? ux : uy;
            w.put(u, 1);
            st = (st << 1 | u) & 63;
            if (++j == k) j = 0;
        }
        return true;
    }
    // hard decisions from step i on in state st, into bits_; returns the step whose check fails, or steps_
    size_t walk(size_t i, unsigned st) {
        const Chunk& t = chunk(rate_);
        const int len = 24 / (period(rate_) + 1) * period(rate_);   // steps of a chunk
        const size_t chunks = n_ / 24;
        const uint8_t* const neg = neg_.data();
        const uint8_t* const zero = zero_.data();
        Writer w(bits_.data(), i);
        size_t c = (i + (size_t)len - 1) / (size_t)len;
        bool ok = walkSteps(i, std::min(steps_, c * (size_t)len), st, w);
        while (ok && c < chunks) {
            Writer v = w;   // (a copy the compiler keeps in registers)
            for (; c < chunks; c++) {
                const uint8_t* const g = neg + 3 * c;
                const uint8_t* const z = zero + 3 * c;
                const uint32_t r = t.of[0][g[0]] ^ t.of[1][g[1]] ^ t.of[2][g[2]] ^ t.state[st];
                if ((r >> len) | z[0] | z[1] | z[2]) break;
                v.put(r, len);
                st = r & 63;
            }
            w = v;
            i = c * (size_t)len;
            if (c < chunks) ok = walkSteps(i, (c + 1) * (size_t)len, st, w);   // a check that fails, or a value that tells nothing
            c++;
        }
        if (ok) walkSteps(i, steps_, st, w);
        w.close();
        return i;
    }
    static long total(const int8_t* q, size_t n) {   // the sizes of n soft values added up
        long sum = 0;
        for (size_t k = 0; k < n; k += 128) {   // (in 16 bits: 128 values of at most 128)
            const size_t e = std::min(n, k + 128);
            uint16_t part = 0;
            for (size_t j = k; j < e; j++) part = (uint16_t)(part + (q[j] < 0 ? -q[j] : q[j]));
            sum += part;
        }
        return sum;
    }
    static uint8_t against(int8_t v, uint8_t bit) {   // the size of a soft value whose sign contradicts the bit, else 0
        const uint8_t neg = (uint8_t)(v >> 7), size = (uint8_t)((uint8_t)(v ^ neg) - neg);
        return (uint8_t)(size & (neg ^ (uint8_t)-bit));
    }
    // the soft values of n steps that the bits d contradict; s: the state before, -1 not known
    static long disagreement(const int8_t* soft, size_t n, const uint8_t* d, int s) {
        const uint8_t* const par = parity();
        unsigned st = s >= 0 ? (unsigned)s : 0;
        long sum = 0;
        for (size_t k = 0; k < std::min(n, (size_t)6); k++) {
            const unsigned u = d[k], p = par[st] ^ (u ? 3u : 0u);
            if (s >= 0) {
                const int x = p & 1 ? -soft[2 * k] : soft[2 * k], y = p & 2 ? -soft[2 * k + 1] : soft[2 * k + 1];
                sum += (x < 0 ? -x : 0) + (y < 0 ? -y : 0);
            }
            st = (st << 1 | u) & 63;
        }
        // from here on the six bits before are bits of d: both outputs without the state, many steps at once
        // (all in bytes, so that the compiler takes 16 steps at a time)
        for (size_t k = 6; k < n; k += 64) {   // (in 16 bits: 128 values of at most 128)
            const size_t e = std::min(n, k + 64);
            uint16_t part = 0;
            for (size_t j = k; j < e; j++) {
                const uint8_t both = (uint8_t)(d[j] ^ d[j - 2] ^ d[j - 3] ^ d[j - 6]), x = (uint8_t)(both ^ d[j - 1]), y = (uint8_t)(both ^ d[j - 5]);
                part = (uint16_t)(part + against(soft[2 * j], x) + against(soft[2 * j + 1], y));
            }
            sum += part;
        }
        return sum;
    }
    int8_t forced() const { return fast8_ ? 31 : 127; }   // (the most the 8-bit decoder takes)
    // strong soft values of a path that ends in state s, two for each of kForce steps
    void force(int s, int8_t* o) const {
        const uint8_t* const par = parity();
        unsigned st = 0;
        const int8_t v = forced();
        for (size_t k = 0; k < kForce; k++) {
            const unsigned u = k + 6 < kForce ? 0u : ((unsigned)s >> (kForce - 1 - k)) & 1u, p = par[st] ^ (u ? 3u : 0u);
            *o++ = (int8_t)(p & 1 ? -v : v); *o++ = (int8_t)(p & 2 ? -v : v);
            st = (st << 1 | u) & 63;
        }
    }
    const int8_t* q_ = nullptr;   // of the call in hand
    size_t n_ = 0, steps_ = 0;
    int rate_ = 0;
    int state_ = -1;               // of the encoder before the next step to decide: the last six bits, the newest at the bottom; -1 not known
    size_t stretch_ = kShort;
    int threads_ = 1;
    bool fast8_ = false;
    std::vector<int8_t> part_;
    std::vector<uint8_t> neg_, zero_, bits_, dec_;
};

} // namespace dvbt
} // namespace dect2
