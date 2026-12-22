// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/isdbt/isdbt_gen.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace isdbt {

namespace {
const int kBranchDelay[4][6] = {{0, 120, 0, 0, 0, 0}, {0, 120, 0, 0, 0, 0}, {0, 40, 80, 120, 0, 0}, {0, 24, 48, 72, 96, 120}};   // by Mod: DQPSK, QPSK, 16QAM, 64QAM

// energy dispersal: 1 + x^14 + x^15, started with 100101010000000 loaded into stages 1..15 (the output is stage 14 xor stage 15, and it feeds
// stage 1, so the last bit of the start value is the oldest): the same sequence as DVB-T, which begins 03 F6 08 34 30 B8 A3 93
struct Prbs {
    unsigned r = 0;
    void reset() { r = 0x4A80; }
    unsigned bit() { const unsigned b = (r ^ (r >> 1)) & 1; r = (r >> 1) | (b << 14); return b; }
};
}

PacketSource countingSource(unsigned seed) {
    auto n = std::make_shared<std::array<unsigned, 3>>();
    n->fill(0);
    return [n, seed](int layer, uint8_t* pkt) {
        const unsigned c = (*n)[layer]++;
        pkt[0] = 0x47;
        const unsigned pid = 0x100 + (unsigned)layer;
        pkt[1] = (uint8_t)(pid >> 8); pkt[2] = (uint8_t)pid; pkt[3] = (uint8_t)(0x10 | (c & 15));
        pkt[4] = (uint8_t)(c >> 24); pkt[5] = (uint8_t)(c >> 16); pkt[6] = (uint8_t)(c >> 8); pkt[7] = (uint8_t)c;
        unsigned x = c * 2654435761u + seed + (unsigned)layer * 97;
        for (int i = 8; i < 188; i++) { x = x * 1664525u + 1013904223u; pkt[i] = (uint8_t)(x >> 24); }
    };
}

bool checkCountingPacket(const uint8_t* pkt, int* layer, unsigned* counter) {
    if (pkt[0] != 0x47) return false;
    const unsigned pid = ((unsigned)(pkt[1] & 0x1F) << 8) | pkt[2];
    if (pid < 0x100 || pid > 0x102) return false;
    const unsigned c = ((unsigned)pkt[4] << 24) | ((unsigned)pkt[5] << 16) | ((unsigned)pkt[6] << 8) | pkt[7];
    if (layer) *layer = (int)(pid - 0x100);
    if (counter) *counter = c;
    return true;
}

PacketSource singleLayerSource(int layer, std::function<void(uint8_t*)> src) {
    return [layer, src](int l, uint8_t* pkt) {
        if (l == layer) { src(pkt); return; }
        std::memset(pkt, 0xFF, 188);
        pkt[0] = 0x47; pkt[1] = 0x1F; pkt[2] = 0xFF; pkt[3] = 0x10;
    };
}

// ---------------------------------------------------------------- one hierarchical layer

namespace {
// A delay line over a stream, in pieces of any length: x[k] becomes the value that went in D positions earlier. The line holds the last D
// values (zeros at the start) and is read and written at pos.
template <class T> void ringDelay(T* x, size_t n, std::vector<T>& v, size_t& pos) {
    const size_t D = v.size();
    if (!D) return;
    while (n) {
        const size_t len = std::min(n, D - pos);
        std::swap_ranges(x, x + len, v.begin() + (long)pos);
        x += len; n -= len; pos += len;
        if (pos == D) pos = 0;
    }
}
// the rough cost of the coding steps, in units of work: a packet in (source and Reed-Solomon), a byte through the outer interleaving, an info
// bit through the convolutional code, a coded bit through the delays and the mapper
constexpr int64_t kPacketCost = 256, kByteCost = 4, kBitCost = 1, kCodedBitCost = 2;
}

// The coding of one frame runs in steps that can stop anywhere (work()), so that the next frame is coded while this one is sent: every stage
// is a stream (the delay lines carry their state), so the cells are the same whatever the pieces.
struct Generator::LayerTx {
    Layer cfg;
    int mode, nc, packets, m;
    dvbt::ConvInterleaver ci{false};
    dvbt::InnerEncoder enc;
    std::vector<std::vector<uint8_t>> ring;   // delay of every bit branch before the mapper
    std::vector<size_t> ringPos;
    std::vector<cf32> dq;      // DQPSK reference of every cell position
    std::vector<uint8_t> byteDelay;   // delay adjustment before byte interleaving: K - 11 packets
    std::vector<uint8_t> bitDelay;    // delay adjustment before bit interleaving: with the 120 cells of the interleaver, a whole frame (or two symbols)
    std::vector<cf32> symDelay;       // delay adjustment before time interleaving, whole symbols
    size_t byteDelayPos = 0, bitDelayPos = 0, symDelayPos = 0;
    std::vector<uint8_t> prbsSeq;     // energy dispersal sequence of one frame, zero where the synchronisation byte sits
    std::vector<cf32> lut;            // constellation by bit label
    cf32 rot[4];                      // DQPSK phase steps
    std::vector<uint8_t> rs, il, bits, coded;   // the frame being coded
    std::vector<cf32> cur, next;      // cells of the frame being sent, of the frame being coded (204 * nc)
    enum Stage { kPackets, kBytes, kEncode, kCells, kDone };
    Stage stage = kDone;
    size_t at = 0, codedN = 0;
    LayerTx(int mode_, const Layer& l, bool twoSymbols) : cfg(l), mode(mode_), nc(dataPerSegment(mode_) * l.segments), packets(packetsPerFrame(mode_, l)), m(bitsPerCell(l.mod)), enc(l.rate), dq((size_t)nc, cf32(1, 0)) {
        byteDelay.assign((size_t)std::max(0, packets - 11) * 204, 0);
        bitDelay.assign((size_t)((twoSymbols ? 2 : kSymbolsPerFrame) * nc - 120) * (size_t)m, 0);
        symDelay.assign((size_t)timeInterleaveAdjust(mode_, l.ti) * (size_t)nc, cf32(0, 0));
        ring.resize((size_t)m);
        ringPos.assign((size_t)m, 0);
        for (int r = 0; r < m; r++) ring[(size_t)r].assign((size_t)kBranchDelay[l.mod][r], 0);
        if (l.mod != kDqpsk) { lut.resize((size_t)1 << m); for (unsigned i = 0; i < lut.size(); i++) lut[i] = mapLabel(l.mod, i); }
        // pi/4-shift DQPSK (Table 3-10): the phase step relative to the same cell of the preceding symbol
        static const float kPi4 = 0.78539816339f;
        static const float theta[4] = {kPi4, -kPi4, 3 * kPi4, -3 * kPi4};   // 00 pi/4, 01 -pi/4, 10 3pi/4, 11 -3pi/4
        for (int i = 0; i < 4; i++) rot[i] = cf32(std::cos(theta[i]), std::sin(theta[i]));
        // the frame starts at the byte after the first synchronisation byte
        const size_t n = (size_t)packets * 204;
        prbsSeq.assign(n, 0);
        Prbs prbs;
        prbs.reset();
        for (size_t j = 0; j < n; j++) {
            unsigned x = 0;
            for (int b = 0; b < 8; b++) x = (x << 1) | prbs.bit();
            if (j % 204 != 203) prbsSeq[j] = (uint8_t)x;      // the synchronisation byte is shifted through but not changed
        }
        const size_t total = (size_t)kSymbolsPerFrame * nc;
        rs.resize(n + 1); il.resize(n); bits.resize(n * 8); coded.resize(n * 16 + 1);
        cur.assign(total, cf32(0, 0)); next.assign(total, cf32(0, 0));
    }
    int64_t frameCost() const { const int64_t n = (int64_t)packets * 204; return packets * kPacketCost + n * kByteCost + n * 8 * kBitCost + (int64_t)kSymbolsPerFrame * nc * m * kCodedBitCost; }
    void start() { stage = kPackets; at = 0; codedN = 0; enc.setPhase(0); }
    // the coding of the next frame, step by step, while `budget` lasts (at least one step); the budget is used up
    void work(int64_t& budget, const PacketSource& src, int li) {
        const size_t n = (size_t)packets * 204, total = (size_t)kSymbolsPerFrame * nc;
        while (budget > 0 && stage != kDone) {
            switch (stage) {
            case kPackets: {   // packets (sync byte first) -> Reed-Solomon
                uint8_t pk[188];
                src(li, pk);
                dvbt::rsEncode(pk, rs.data() + at * 204);
                budget -= kPacketCost;
                if (++at == (size_t)packets) { rs[n] = 0x47; stage = kBytes; at = 0; }
                break;
            }
            case kBytes: {     // a packet's bytes: energy dispersal, delay, byte interleaving, to bits
                uint8_t* s = rs.data() + 1 + at;
                for (size_t j = 0; j < 204; j++) s[j] ^= prbsSeq[at + j];
                ringDelay(s, 204, byteDelay, byteDelayPos);
                ci.process(s, il.data() + at, 204);
                for (size_t i = at; i < at + 204; i++) { const unsigned v = il[i]; uint8_t* d = &bits[i * 8]; for (int b = 0; b < 8; b++) d[b] = (uint8_t)((v >> (7 - b)) & 1); }
                budget -= 204 * kByteCost;
                at += 204;
                if (at == n) { stage = kEncode; at = 0; }
                break;
            }
            case kEncode: {
                const size_t len = std::min<size_t>(n * 8 - at, 4096);
                codedN += enc.encode(bits.data() + at, len, coded.data() + codedN);
                budget -= (int64_t)len * kBitCost;
                at += len;
                if (at == n * 8) {
                    at = 0;
                    if (codedN != total * (size_t)m) { std::fill(next.begin(), next.end(), cf32(0, 0)); stage = kDone; }
                    else stage = kCells;
                }
                break;
            }
            case kCells: {     // bit delay, the delay of every bit branch, mapping, symbol delay
                const size_t len = std::min<size_t>(total - at, 1024);
                uint8_t* c = coded.data() + at * (size_t)m;
                ringDelay(c, len * (size_t)m, bitDelay, bitDelayPos);
                cf32* o = next.data() + at;
                for (size_t k = 0; k < len; k++, c += m) {
                    unsigned label = 0;
                    for (int r = 0; r < m; r++) {
                        unsigned b = c[r];
                        std::vector<uint8_t>& h = ring[(size_t)r];
                        if (!h.empty()) {
                            size_t& p = ringPos[(size_t)r];
                            const uint8_t old = h[p];
                            h[p] = (uint8_t)b;
                            b = old;
                            if (++p == h.size()) p = 0;
                        }
                        label = (label << 1) | b;
                    }
                    if (cfg.mod == kDqpsk) {
                        cf32& st = dq[(at + k) % (size_t)nc];
                        st *= rot[label];
                        const float mag = std::abs(st);
                        if (mag > 0) st /= mag;
                        o[k] = st;
                    } else o[k] = lut[label];
                }
                ringDelay(o, len, symDelay, symDelayPos);
                budget -= (int64_t)(len * (size_t)m) * kCodedBitCost;
                at += len;
                if (at == total) stage = kDone;
                break;
            }
            case kDone: break;
            }
        }
    }
};

// ---------------------------------------------------------------- generator

struct Generator::Plan {
    struct Ctrl { uint16_t idx; uint8_t isTmcc; };
    struct Seg {
        bool used = false;
        int layer = 0, local = 0;
        std::vector<uint32_t> src;                 // for data cell i of the segment after frequency interleaving: index into the time interleaved cells (segment * dps + j)
        std::vector<uint8_t> w;                    // pilot PRBS of the segment
        std::vector<cf32> tmpl[4];                 // carriers of the segment by symbol number modulo four, pilots in place, data and control carriers empty
        std::vector<uint16_t> dataIdx[4];
        std::vector<Ctrl> ctrl[4];
    };
    Seg seg[kSegments];
    std::vector<int> kmap;                         // carrier -> IFFT bin
    std::vector<cf32> timeInter, dataOut;          // working arrays, segment * dps + i
    int firstSeg[3] = {0, 0, 0};
};

Generator::Generator(const Params& p, PacketSource src, unsigned) : p_(p), N_(fftN(p.mode) / tsbDecimation(p.tsb)), G_(guardSamples(p.mode, p.guard) / tsbDecimation(p.tsb)), K_(totalCarriers(p.mode)), src_(std::move(src)) {
    if (!src_) src_ = countingSource();
    segmentLayout(p_, seg_);
    for (int i = 0; i < 3; i++) tx_.emplace_back(p_.layer[i].used() ? new LayerTx(p.mode, p_.layer[i], p.bitDelayTwoSymbols) : nullptr);
    const int dps = dataPerSegment(p.mode);
    fifo_.resize((size_t)kSegments * (size_t)dps);
    fifoPos_.assign(fifo_.size(), 0);
    int maxI = 0;
    for (int s = 0; s < kSegments; s++) {
        if (seg_[s].layer < 0) continue;
        const int I = interleavingLength(p.mode, p_.layer[seg_[s].layer].ti);
        maxI = std::max(maxI, I);
        for (int i = 0; i < dps; i++) fifo_[(size_t)s * dps + (size_t)i].assign((size_t)I * (size_t)((i * 5) % 96), cf32(0, 0));
    }
    carriers_.assign((size_t)kSymbolsPerFrame * K_, cf32(0, 0));
    chain_.assign((size_t)K_, 0);
    fft_ = new Fft(N_);
    {   // the layout: where every segment's cells come from, the carrier roles and pilots of the four symbol phases
        plan_.reset(new Plan);
        Plan& P = *plan_;
        const int cps = carriersPerSegment(p.mode);
        const uint16_t* rand = p.mode == 1 ? tables::kRandomizing1 : p.mode == 2 ? tables::kRandomizing2 : tables::kRandomizing3;
        for (int s = kSegments - 1; s >= 0; s--) if (seg_[s].layer >= 0) P.firstSeg[seg_[s].layer] = s;
        P.timeInter.assign((size_t)kSegments * dps, cf32(0, 0));
        P.dataOut.assign((size_t)kSegments * dps, cf32(0, 0));
        for (int g = 0; g < 3; g++) {
            std::vector<int> members;
            for (int s = 0; s < kSegments; s++) if (seg_[s].layer >= 0 && seg_[s].group == g) members.push_back(s);
            const int n = (int)members.size();
            for (int k = 0; k < n; k++) {
                Plan::Seg& S = P.seg[members[(size_t)k]];
                S.src.assign((size_t)dps, 0);
                for (int i = 0; i < dps; i++) {
                    const int j = (i + k) % dps;
                    uint32_t flat;
                    if (g == 0) flat = (uint32_t)(members[(size_t)k] * dps + j);
                    else { const int q = j * n + k; flat = (uint32_t)(members[(size_t)(q / dps)] * dps + q % dps); }
                    S.src[(size_t)rand[i]] = flat;      // dataOut[rand[i]] = value
                }
            }
        }
        std::vector<uint8_t> roles((size_t)cps);
        for (int s = 0; s < kSegments; s++) {
            if (seg_[s].layer < 0) continue;
            Plan::Seg& S = P.seg[s];
            S.used = true; S.layer = seg_[s].layer; S.local = s - P.firstSeg[S.layer];
            S.w = prbsW(p.mode, s);
            for (int ph = 0; ph < 4; ph++) {
                segmentRoles(p.mode, s, seg_[s].diff, ph, roles.data());
                S.tmpl[ph].assign((size_t)cps, cf32(0, 0));
                for (int i = 0; i < cps; i++) {
                    switch (roles[(size_t)i]) {
                    case kData: S.dataIdx[ph].push_back((uint16_t)i); break;
                    case kSP: case kCP: S.tmpl[ph][(size_t)i] = cf32(pilotValue(S.w[(size_t)i]), 0); break;
                    case kTMCC: case kAC1: case kAC2: S.ctrl[ph].push_back({(uint16_t)i, (uint8_t)(roles[(size_t)i] == kTMCC)}); break;
                    }
                }
            }
        }
        P.kmap.resize((size_t)K_);
        const int kc = centerCarrier(p.mode);
        for (int k = 0; k < K_; k++) P.kmap[(size_t)k] = ((k - kc) % N_ + N_) % N_;
    }
    X_.assign((size_t)N_, cf32(0, 0));
    int64_t cost = 0;
    for (auto& t : tx_) if (t) { t->start(); cost += t->frameCost(); }
    budget_ = (size_t)(cost / (kSymbolsPerFrame - 8) + 1);   // done a few symbols before the frame it is for
    // run the interleavers full before the first frame that is handed out
    int adj = 0;
    for (int li = 0; li < 3; li++) if (p_.layer[li].used()) adj = std::max(adj, timeInterleaveAdjust(p.mode, p_.layer[li].ti));
    const int warm = (95 * maxI + adj + 2 * 204) / kSymbolsPerFrame + 4;   // the time interleaver, then a frame for the byte delay and some for the coder
    for (int i = 0; i < warm * kSymbolsPerFrame; i++) produceSymbol(nullptr);
    frames_ = 0;
}

Generator::~Generator() { delete fft_; }

void Generator::nextFrame(std::vector<cf32>& out) {
    out.resize((size_t)frameSamples());
    for (int i = 0; i < kSymbolsPerFrame; i++) produceSymbol(out.data() + (size_t)i * (size_t)(N_ + G_));
}

void Generator::nextSymbol(std::vector<cf32>& out) {
    out.resize((size_t)(N_ + G_));
    produceSymbol(out.data());
}

void Generator::codeAhead(size_t budget) {
    int64_t b = (int64_t)budget;
    for (int li = 0; li < 3 && b > 0; li++)   // a layer's packets all before the next layer's, as a whole frame at once would take them
        if (tx_[(size_t)li]) tx_[(size_t)li]->work(b, src_, li);
}

void Generator::beginFrame() {
    // 1. the channel coding of every layer for the whole frame: done while the last frame was sent (all of it before the first frame)
    codeAhead((size_t)1 << 60);
    for (auto& t : tx_) if (t) { t->cur.swap(t->next); t->start(); }
    const bool evenFrame = (frames_ % 2) == 0;
    uint8_t tmccInfo[kTmccInfoBits];
    tmccPack(tmccFromParams(p_), tmccInfo);
    tmccFrameBits(tmccInfo, evenFrame, true, tmccDiff_);
    tmccFrameBits(tmccInfo, evenFrame, false, tmccSync_);
}

void Generator::produceSymbol(cf32* out) {
    const int mode = p_.mode, dps = dataPerSegment(mode), cps = carriersPerSegment(mode);
    Plan& P = *plan_;
    const int sym = sym_;
    if (sym == 0) beginFrame();
    codeAhead(budget_);   // a share of the next frame's coding
    const float scale = 1.f / std::sqrt((float)(edgeCarrier(mode, p_.tsb) - firstPosition(p_.tsb) * cps + 1) * 1.04f);
    {
        // 2. combine the layers into data segments and interleave in time
        for (int s = 0; s < kSegments; s++) {
            const Plan::Seg& S = P.seg[s];
            if (!S.used) continue;
            const cf32* in = &tx_[(size_t)S.layer]->cur[(size_t)sym * (size_t)tx_[(size_t)S.layer]->nc + (size_t)S.local * (size_t)dps];
            cf32* o = &P.timeInter[(size_t)s * dps];
            for (int i = 0; i < dps; i++) {
                auto& f = fifo_[(size_t)s * dps + (size_t)i];
                if (f.empty()) { o[i] = in[i]; continue; }
                size_t& pos = fifoPos_[(size_t)s * dps + (size_t)i];
                o[i] = f[pos];
                f[pos] = in[i];
                if (++pos == f.size()) pos = 0;
            }
        }
        // 3. frequency interleaving, rotation and randomizing (the permutation is in the plan)
        for (int s = 0; s < kSegments; s++) {
            const Plan::Seg& S = P.seg[s];
            if (!S.used) continue;
            cf32* o = &P.dataOut[(size_t)s * dps];
            for (int i = 0; i < dps; i++) o[i] = P.timeInter[S.src[(size_t)i]];
        }
        // 4. the OFDM frame structure: data and pilots on the carriers
        cf32* car = &carriers_[(size_t)sym * K_];
        std::fill(car, car + K_, cf32(0, 0));
        for (int pos = 0; pos < kSegments; pos++) {
            const int s = kSegmentAtPosition[pos];
            const Plan::Seg& S = P.seg[s];
            if (!S.used) continue;
            const bool diff = seg_[s].diff;
            const int ph = diff ? 0 : sym % 4;
            cf32* c0 = car + (size_t)pos * cps;
            std::copy(S.tmpl[ph].begin(), S.tmpl[ph].end(), c0);
            const cf32* d = &P.dataOut[(size_t)s * dps];
            const std::vector<uint16_t>& di = S.dataIdx[ph];
            for (size_t q = 0; q < di.size(); q++) c0[di[q]] = d[q];
            const uint8_t* tb = diff ? tmccDiff_ : tmccSync_;
            for (const Plan::Ctrl& cc : S.ctrl[ph]) {
                // differential BPSK: the reference of symbol 0 is the pilot sequence, then every 1 flips the phase
                uint8_t& c = chain_[(size_t)pos * cps + cc.idx];
                if (sym == 0) c = S.w[cc.idx];
                else c ^= cc.isTmcc ? tb[sym] : 1;
                c0[cc.idx] = cf32(c ? -kPilotAmp : kPilotAmp, 0);
            }
        }
        const int kEdge = edgeCarrier(mode, p_.tsb);
        car[kEdge] = cf32(edgeCarrierValue(mode, p_.tsb), 0);
        // 5. IFFT with the guard interval (ISDB-TSB: the narrow band only, at its own rate)
        if (out) {
            std::vector<cf32>& X = X_;
            std::fill(X.begin(), X.end(), cf32(0, 0));
            for (int k = firstPosition(p_.tsb) * cps; k <= kEdge; k++) X[(size_t)P.kmap[(size_t)k]] = car[k];
            fft_->inverse(X.data());
            cf32* o = out;
            for (int i = 0; i < N_; i++) o[G_ + i] = X[(size_t)i] * scale;
            for (int i = 0; i < G_; i++) o[i] = o[N_ + i];
        }
    }
    if (++sym_ == kSymbolsPerFrame) { sym_ = 0; frames_++; }
}

} // namespace isdbt
} // namespace dect2
