// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-S test signal generator, see isdbs.h. Nothing is transmitted: the samples only exist in memory or in a file.
#include "dect2/isdbs/isdbs.h"
#include "dect2/dvbs/dvbs_gen.h"
#include "isdbs_fec.h"
#include "dect2/fec/fec_proto.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>
#if defined(DECT2_X86_DISPATCH) && defined(__SSE2__)
#include <immintrin.h>
#define ISDBS_AVX2 1
#endif

namespace dect2 {
namespace isdbs {

bool tmccFromStreams(const std::vector<StreamCfg>& in, int change, Tmcc& t, std::string* err, std::vector<int>* orderOut) {
    auto fail = [&](const char* m) { if (err) *err = m; return false; };
    if (in.empty() || in.size() > (size_t)kMaxStreams) return fail("1 to 8 streams");
    // most efficient first (BO.1408 3.2); streams of one modulation keep their order, and the relative numbers follow the slots (TR-B15 6.1.1)
    std::vector<int> order(in.size());
    for (size_t i = 0; i < in.size(); i++) order[i] = (int)i;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return efficiencyRank(in[(size_t)a].mod) < efficiencyRank(in[(size_t)b].mod); });
    Tmcc r;
    r.change = change & 31;
    int slot = 0, groups = 0;
    for (size_t i = 0; i < order.size(); i++) {
        const StreamCfg& c = in[(size_t)order[i]];
        if (!isMod(c.mod)) return fail("a stream needs a modulation");
        if (c.slots < 1 || c.slots % slotUnit(c.mod)) return fail("the slots of a stream must be a whole number of units of its modulation");
        if (slot + c.slots > kSlots) return fail("more than 48 slots");
        if (c.tsId == 0xFFFF) return fail("TS id 0xFFFF marks an unused relative number");
        if (groups > 0 && r.mode[groups - 1] == c.mod) r.count[groups - 1] += c.slots;
        else {
            if (groups >= kMaxGroups) return fail("more than four modulations");
            r.mode[groups] = c.mod; r.count[groups] = c.slots; groups++;
        }
        for (int k = 0; k < c.slots; k++) r.slotTs[(size_t)(slot + k)] = (uint8_t)i;
        r.tsId[i] = c.tsId;
        slot += c.slots;
    }
    if (slot != kSlots) return fail("the streams must take all 48 slots (as on the air)");
    r.valid = true;
    t = r;
    if (orderOut) *orderOut = order;
    return true;
}

namespace {
constexpr int kTapStride = 24;                // a row of the pulse table: 2 * half taps, then zeros up to three 8-float vectors
constexpr uint64_t kPosOne = 1ull << 40;      // the fraction of the sample position (40 bits)

#if defined(ISDBS_AVX2)
// one shaped sample: the 24 taps of the nearest phase against the real and imaginary symbols (three multiply-adds each), then the next position
DECT2_AVX2_TARGET DECT2_SIMD_BODY void shapeOneAvx2(const float* hr, const float* hi, const float* tp, long long first, long long& k0, uint64_t& frac,
                                                    long long dtInt, uint64_t dtFrac, __m256& ar, __m256& ai) {
    const int p0 = (int)(((frac >> 29) + 1) >> 1);
    const float* r = tp + (size_t)p0 * kTapStride;
    const size_t at = (size_t)(k0 + first);
    const __m256 t0 = _mm256_loadu_ps(r), t1 = _mm256_loadu_ps(r + 8), t2 = _mm256_loadu_ps(r + 16);
    ar = _mm256_mul_ps(_mm256_loadu_ps(hr + at), t0);
    ai = _mm256_mul_ps(_mm256_loadu_ps(hi + at), t0);
    ar = _mm256_fmadd_ps(_mm256_loadu_ps(hr + at + 8), t1, ar);
    ai = _mm256_fmadd_ps(_mm256_loadu_ps(hi + at + 8), t1, ai);
    ar = _mm256_fmadd_ps(_mm256_loadu_ps(hr + at + 16), t2, ar);
    ai = _mm256_fmadd_ps(_mm256_loadu_ps(hi + at + 16), t2, ai);
    frac += dtFrac;
    k0 += dtInt;
    if (frac >= kPosOne) { frac -= kPosOne; k0++; }
}
// the sums of four samples' lanes, as their four complex values (re, im, re, im, ...)
DECT2_AVX2_TARGET DECT2_SIMD_BODY __m256 sum4Avx2(__m256 r0, __m256 i0, __m256 r1, __m256 i1, __m256 r2, __m256 i2, __m256 r3, __m256 i3) {
    const __m256 g0 = _mm256_hadd_ps(_mm256_hadd_ps(r0, i0), _mm256_hadd_ps(r1, i1));   // lane halves: r0 i0 r1 i1
    const __m256 g1 = _mm256_hadd_ps(_mm256_hadd_ps(r2, i2), _mm256_hadd_ps(r3, i3));   // r2 i2 r3 i3
    return _mm256_add_ps(_mm256_permute2f128_ps(g0, g1, 0x20), _mm256_permute2f128_ps(g0, g1, 0x31));
}
// pass 1 of produce() on AVX2 + FMA: four samples at a time, times `scale`
DECT2_AVX2_TARGET void shapeAvx2(const float* hr, const float* hi, const float* tp, long long first, long long& k0io, uint64_t& fracio,
                                 long long dtInt, uint64_t dtFrac, float scale, cf32* dst, size_t n) {
    long long k0 = k0io;
    uint64_t frac = fracio;
    float* df = reinterpret_cast<float*>(dst);
    const __m256 sc = _mm256_set1_ps(scale);
    __m256 r0, i0, r1, i1, r2, i2, r3, i3;
    size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r0, i0);
        shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r1, i1);
        shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r2, i2);
        shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r3, i3);
        _mm256_storeu_ps(df + 2 * i, _mm256_mul_ps(sum4Avx2(r0, i0, r1, i1, r2, i2, r3, i3), sc));
    }
    if (i < n) {   // the last one to three samples (the unused lanes repeat the last one)
        const size_t c = n - i;
        shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r0, i0);
        r1 = r2 = r3 = r0; i1 = i2 = i3 = i0;
        if (c > 1) { shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r1, i1); r2 = r3 = r1; i2 = i3 = i1; }
        if (c > 2) { shapeOneAvx2(hr, hi, tp, first, k0, frac, dtInt, dtFrac, r2, i2); r3 = r2; i3 = i2; }
        float tmp[8];
        _mm256_storeu_ps(tmp, _mm256_mul_ps(sum4Avx2(r0, i0, r1, i1, r2, i2, r3, i3), sc));
        memcpy(df + 2 * i, tmp, c * 2 * sizeof(float));
    }
    k0io = k0;
    fracio = frac;
}
#endif
}  // namespace

struct Generator::Impl {
    GenConfig cfg;
    std::string err;
    bool ok = false;
    Tmcc tmcc;                                          // layout of the super-frame being sent
    uint64_t frame = 0, super = 0;
    uint64_t packets = 0;
    FrameEncoder enc;
    // pulse shaping
    static constexpr int kPhases = 1024;
    int half = 10;
    std::vector<float> taps;                            // kPhases + 1 rows of kTapStride (2 * half taps, then zeros)
    std::vector<float> histR, histI;                    // symbols (real and imaginary parts apart, so the shaping sums vectorise), index 0 is symbol base
    long long base = 0;
    static constexpr uint64_t kOne = kPosOne;
    long long k0 = 0;                                   // symbol before the next sample, and the fraction after it (40 bits)
    uint64_t frac = 0, dtFrac = 0;
    long long dtInt = 0;
    double dt = 0;                                      // symbols per sample
    std::complex<double> rot{1.0, 0.0}, step{1.0, 0.0};
    std::mt19937 rng;
    std::vector<float> noiseTab;                        // Gaussian values drawn once, picked at random per sample
    uint64_t xs = 0x9E3779B97F4A7C15ull;
    uint32_t nextRnd() { xs ^= xs << 13; xs ^= xs >> 7; xs ^= xs << 17; return (uint32_t)(xs >> 32); }
    float noiseSigma = 0, scale = 1;

    bool second(uint64_t sf) const { return cfg.changeAfterSuper >= 0 && sf >= (uint64_t)cfg.changeAfterSuper; }
    const std::vector<StreamCfg>& streamsAt(uint64_t sf) const { return second(sf) ? cfg.streams2 : cfg.streams; }

    // The super-frame being sent goes out a frame at a time. The byte interleaver crosses all eight frames, so a super-frame's packets must all
    // be in before its first frame: they are taken (and Reed-Solomon coded and interleaved) a frame's worth at a time while the super-frame
    // before it is sent, so that no frame costs much more than another (a transmitter underruns on the slowest call, not the average one).
    struct Ahead {                                      // the packets of the next super-frame
        uint64_t sf = 0;
        int f = 0;                                      // frames of packets done
        std::vector<int> order;
        Tmcc now;
        Layout L;
        std::vector<uint8_t> inter;                     // interleaved bytes, slot by slot of each frame
    } ahead;
    bool begun = false;
    Layout L;                                           // layout of the super-frame being sent
    std::vector<uint8_t> inter;
    uint8_t tm[kTmccCoded];
    int curF = kFramesPerSuper;                         // next frame of the super-frame being sent
    std::vector<std::vector<uint8_t>> gb;
    std::vector<cf32> frameBuf;
    std::vector<uint8_t> prbs;                          // energy dispersal byte of (frame, slot, byte), as prbsByte()
    std::vector<int> ilvAt;                             // interleaving: where byte j of frame f lands in the super-frame's bytes (slot 0)

    void beginAhead(uint64_t sf) {
        ahead.sf = sf;
        ahead.f = 0;
        ahead.order.clear();
        ahead.now = Tmcc();
        tmccFromStreams(streamsAt(sf), second(sf) ? 1 : 0, ahead.now, nullptr, &ahead.order);
        ahead.L = Layout();
        ahead.L.build(ahead.now);
        ahead.inter.assign((size_t)kFramesPerSuper * kSlots * kSlotBytes, 0);
    }
    // one frame's packets of the next super-frame -> RS(204,188) -> energy dispersal (the sync byte is left alone and not sent) -> byte
    // interleaving of each slot across the eight frames
    void aheadFrame() {
        const int f = ahead.f++;
        const std::vector<StreamCfg>& st = streamsAt(ahead.sf);
        for (int s = 0; s < kSlots; s++) {
            uint8_t ts[188], rs[204];
            memset(ts, 0xFF, sizeof ts); ts[0] = 0x47; ts[1] = 0x1F; ts[2] = 0xFF; ts[3] = 0x10;   // null packet (dummy slots)
            if (ahead.L.ordinal[(size_t)s] >= 0) {
                const StreamCfg& c = st[(size_t)ahead.order[ahead.now.slotTs[(size_t)s]]];
                if (c.src) c.src(ts);
                ts[0] = 0x47;
                packets++;
            }
            fecp::rs204Encode(ts, rs);
            const uint8_t* pr = &prbs[(size_t)(f * kSlots + s) * 204];
            const int* at = &ilvAt[(size_t)f * kSlotBytes];
            uint8_t* to = ahead.inter.data() + (size_t)s * kSlotBytes;
            for (int j = 0; j < kSlotBytes; j++) to[at[j]] = rs[j + 1] ^ pr[j];
        }
    }

    // the next frame (kFrameSyms symbols)
    __attribute__((noinline)) void nextFrame(cf32* out) {
        if (curF == kFramesPerSuper) {
            if (!begun) { beginAhead(super); begun = true; }
            while (ahead.f < kFramesPerSuper) aheadFrame();   // only the very first super-frame is coded here all at once
            const uint64_t sf = ahead.sf;
            super = sf + 1;
            tmcc = ahead.now;
            L = ahead.L;
            inter.swap(ahead.inter);
            // the TMCC is sent two super-frames ahead of the frames it describes (TR-B15 6.2.1)
            Tmcc announced;
            tmccFromStreams(streamsAt(sf + 2), second(sf + 2) ? 1 : 0, announced);
            const auto info = tmccPack(announced);
            tmccEncode(info.data(), tm);
            curF = 0;
            beginAhead(sf + 1);
        }
        const int f = curF++;
        gb.resize(L.groups.size());
        for (size_t g = 0; g < L.groups.size(); g++) {
            gb[g].clear();
            const auto& G = L.groups[g];
            for (int s = G.firstSlot; s < G.firstSlot + G.count; s++)
                if (L.ordinal[(size_t)s] >= 0) { const uint8_t* p = &inter[(size_t)(f * kSlots + s) * kSlotBytes]; gb[g].insert(gb[g].end(), p, p + kSlotBytes); }
        }
        uint8_t hb[kHeaderBits];
        headerBits(tm, f, hb);
        if (cfg.burstData) {
            std::vector<float> bd((size_t)kBlocks * kBurstSyms);
            for (auto& v : bd) v = (rng() & 1) ? -1.f : 1.f;
            enc.encode(L, hb, gb, out, bd.data());
        } else {
            enc.encode(L, hb, gb, out);
        }
        frame++;
        aheadFrame();   // a frame's share of the next super-frame's packets
    }

    __attribute__((noinline)) void ensureSymbols(long long upto) {   // symbols with index < upto exist
        while (base + (long long)histR.size() < upto) {
            frameBuf.resize((size_t)kFrameSyms);
            nextFrame(frameBuf.data());
            const size_t o = histR.size();
            histR.resize(o + (size_t)kFrameSyms);
            histI.resize(o + (size_t)kFrameSyms);
            float* r = histR.data() + o;
            float* q = histI.data() + o;
            for (size_t i = 0; i < (size_t)kFrameSyms; i++) { r[i] = frameBuf[i].real(); q[i] = frameBuf[i].imag(); }
        }
    }

    void produce(cf32* dst, size_t n) {   // straight into the caller's buffer: the cost of a call follows its size
        ensureSymbols(k0 + (long long)((double)n * dt) + half + 12);   // the AVX2 path reads kTapStride symbols from k0 - half + 1
        const float* hr = histR.data();
        const float* hi = histI.data();
        const float* tp = taps.data();
        const int span = 2 * half;
        const bool plain = noiseSigma <= 0 && step == std::complex<double>(1.0, 0.0) && rot == std::complex<double>(1.0, 0.0);
        bool scaled = false;
        // pass 1: the shaped samples, the position kept in fixed point (symbol number and a 40-bit fraction), the nearest of the fine phases
#if defined(ISDBS_AVX2)
        if (cpuHasAvx2()) {
            shapeAvx2(hr, hi, tp, -half + 1 - base, k0, frac, dtInt, dtFrac, plain ? scale : 1.f, dst, n);
            scaled = plain;
        } else
#endif
        for (size_t i = 0; i < n; i++) {
            const int p0 = (int)(((frac >> 29) + 1) >> 1);   // 0 .. kPhases
            const float* r0 = tp + (size_t)p0 * (size_t)kTapStride;
            const size_t at = (size_t)(k0 - half + 1 - base);
            const float* sr = hr + at;
            const float* si = hi + at;
            float a0r[4] = {0, 0, 0, 0}, a0i[4] = {0, 0, 0, 0};
            for (int m = 0; m < span; m += 4)
                for (int l = 0; l < 4; l++) { a0r[l] += sr[m + l] * r0[m + l]; a0i[l] += si[m + l] * r0[m + l]; }
            dst[i] = cf32((a0r[0] + a0r[2]) + (a0r[1] + a0r[3]), (a0i[0] + a0i[2]) + (a0i[1] + a0i[3]));
            frac += dtFrac;
            k0 += dtInt;
            if (frac >= kOne) { frac -= kOne; k0++; }
        }
        // pass 2: carrier offset, noise and level (without either, the level alone: a turn by exactly 1 + 0j changes no value)
        if (plain) {
            if (!scaled) for (size_t i = 0; i < n; i++) dst[i] = cf32(dst[i].real() * scale, dst[i].imag() * scale);
        } else for (size_t i = 0; i < n; i++) {
            const double re = dst[i].real(), im = dst[i].imag();
            const double orr = re * rot.real() - im * rot.imag(), oi = re * rot.imag() + im * rot.real();
            rot = std::complex<double>(rot.real() * step.real() - rot.imag() * step.imag(), rot.real() * step.imag() + rot.imag() * step.real());
            if ((i & 1023) == 1023) rot /= std::abs(rot);
            float nr = 0, ni = 0;
            if (noiseSigma > 0) { const uint32_t u = nextRnd(), v = nextRnd(); nr = noiseTab[u & 0x3FFFF] * noiseSigma; ni = noiseTab[v & 0x3FFFF] * noiseSigma; }
            dst[i] = cf32(((float)orr + nr) * scale, ((float)oi + ni) * scale);
        }
        // drop symbols that can no longer be reached
        const long long keepFrom = k0 - half;
        if (keepFrom - base > 10 * kFrameSyms) {
            const long long cut = keepFrom - base;
            histR.erase(histR.begin(), histR.begin() + cut);
            histI.erase(histI.begin(), histI.begin() + cut);
            base += cut;
        }
    }
};

Generator::Generator(const GenConfig& cfg) : p_(new Impl) {
    Impl& m = *p_;
    m.cfg = cfg;
    if (!tmccFromStreams(cfg.streams, 0, m.tmcc, &m.err)) return;
    if (cfg.changeAfterSuper >= 0) { Tmcc t2; if (!tmccFromStreams(cfg.streams2, 1, t2, &m.err)) return; }
    m.rng.seed(cfg.seed);
    m.half = std::max(6, 10);
    m.taps.assign((size_t)(Impl::kPhases + 1) * kTapStride, 0.f);
    for (int p = 0; p <= Impl::kPhases; p++)
        for (int mm = 0; mm < 2 * m.half; mm++) {
            // sample at fractional position fr = p / kPhases after symbol k0; symbol k = k0 - half + 1 + mm sits (fr + half - 1 - mm) symbol periods away
            const double d = (double)p / Impl::kPhases + (double)(m.half - 1 - mm);
            m.taps[(size_t)p * kTapStride + (size_t)mm] = (float)dvbs::rrcAt(d, kRollOff);
        }
    m.prbs.resize((size_t)kFramesPerSuper * kSlots * 204);
    for (int f = 0; f < kFramesPerSuper; f++)
        for (int s = 0; s < kSlots; s++)
            for (int b = 1; b <= kSlotBytes; b++) m.prbs[(size_t)(f * kSlots + s) * 204 + (size_t)(b - 1)] = prbsByte(f, s, b);
    m.ilvAt.resize((size_t)kFramesPerSuper * kSlotBytes);
    for (int f = 0; f < kFramesPerSuper; f++)
        for (int j = 0; j < kSlotBytes; j++) { int F, k; interleavePos(f, j, F, k); m.ilvAt[(size_t)f * kSlotBytes + (size_t)j] = F * kSlots * kSlotBytes + k; }
    m.dt = cfg.symbolRate * (1.0 + cfg.clockPpm * 1e-6) / cfg.sampleRate;
    { const double fl = std::floor(m.dt); m.dtInt = (long long)fl; m.dtFrac = (uint64_t)std::llround((m.dt - fl) * (double)Impl::kOne); if (m.dtFrac >= Impl::kOne) { m.dtFrac -= Impl::kOne; m.dtInt++; } }
    m.base = -(long long)m.half;
    // the history holds at most about 12 frames (produce() drops what it has passed beyond 10): its memory is taken and touched now, so that
    // no block later pays for a reallocation and its page faults
    m.histR.assign((size_t)(14 * kFrameSyms), 0.f);
    m.histI.assign((size_t)(14 * kFrameSyms), 0.f);
    m.histR.resize((size_t)m.half);
    m.histI.resize((size_t)m.half);
    const double w = 2.0 * dect2::math::kPi * cfg.cfoHz / cfg.sampleRate;
    m.step = std::complex<double>(std::cos(w), std::sin(w));
    if (cfg.snrDb < 150) {
        const double esn0 = std::pow(10.0, cfg.snrDb / 10.0);
        const double var = (cfg.sampleRate / cfg.symbolRate) / esn0;   // complex noise power per sample for unit signal power
        m.noiseSigma = (float)std::sqrt(var / 2.0);
        std::normal_distribution<float> nd(0.f, 1.f);
        m.noiseTab.resize(1u << 18);
        for (auto& v : m.noiseTab) v = nd(m.rng);
        m.xs ^= (uint64_t)cfg.seed * 0xD1B54A32D192ED03ull + 1;
        m.scale = (float)(cfg.level / std::sqrt(1.0 + var));
    } else {
        m.scale = (float)cfg.level;
    }
    m.ok = true;
}

Generator::~Generator() = default;
bool Generator::ok() const { return p_->ok; }
const std::string& Generator::error() const { return p_->err; }
const Tmcc& Generator::tmcc() const { return p_->tmcc; }
uint64_t Generator::packetsSent() const { return p_->packets; }
uint64_t Generator::framesSent() const { return p_->frame; }
double Generator::sampleRate() const { return p_->cfg.sampleRate; }

void Generator::generate(cf32* out, size_t n) {
    Impl& m = *p_;
    if (!m.ok) { std::fill(out, out + n, cf32(0, 0)); return; }
    for (size_t done = 0; done < n;) {
        const size_t take = std::min<size_t>(n - done, 8192);
        m.produce(out + done, take);
        done += take;
    }
}

}  // namespace isdbs
}  // namespace dect2
