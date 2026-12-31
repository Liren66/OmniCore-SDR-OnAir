// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dvbt/dvbt_fec.h"
#include "dect2/common/stage_prof.h"
#include "dect2/fec/fec_proto.h"
#include "dect2/dsp/gpu_viterbi.h"
#include "dvbt_soft.h"
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace dvbt {

void FecDecoder::configure(const Params& p) {
    if (!(p == p_) || p_.mode != p.mode) { p_ = p; reset(); }
    else p_ = p;
}

void FecDecoder::reset() {
    st_ = FecStats();
    cells_.clear(); llrQueue_.clear(); blkCells_.clear(); blkN0_.clear(); bits_.clear(); bytes_.clear(); after_.clear(); out_.clear();
    dropCode();
    aligned_ = false;
    deint_ = ConvInterleaver(true);
    groupIdx_ = 0; haveGroup_ = false; warm_ = 0; syncMisses_ = 0; syncSearches_ = 0;
}

void FecDecoder::dropCode() {
    st_.phaseLocked = false;
    window_.clear(); next_ = 0;
    clean_.reset();
}

void FecDecoder::pushSymbol(const cf32* cells, const float* n0, int symIdx, int frameIdx) {
    const int Ns = dataCarriers(p_.mode), v = bitsPerCell(p_.mod), B = interleaverSymbols(p_);
    // the in-depth interleaver (annex F): collect the two or four symbols of a 6048-cell block, then de-interleave the block as a whole
    bool odd = (symIdx & 1) != 0;
    if (B > 1) {
        if (symIdx % B == 0) { blkCells_.clear(); blkN0_.clear(); blkOdd_ = interleaverOdd(p_, frameIdx, symIdx); }
        else if (blkCells_.empty()) return;   // started inside a block: from the next one on
        blkCells_.insert(blkCells_.end(), cells, cells + Ns);
        blkN0_.insert(blkN0_.end(), n0, n0 + Ns);
        if ((int)blkCells_.size() < Ns * B) return;
        cells = blkCells_.data(); n0 = blkN0_.data(); odd = blkOdd_;
    }
    const int N = Ns * B;
    // Hierarchical modulation: the high-priority stream is the first two bits of every cell (y0, y1: the quadrant), bit-interleaved by
    // branches I0 and I1 exactly like QPSK, and coded at the HP rate. The LP stream is the other v - 2 bits (branches I2..), at the LP rate.
    const int m = p_.hier ? (lp_ ? v - 2 : 2) : v;
    DECT2_STAGE_VAR(dm, "dvbt.demap");
    if (p_.hier) {
        static thread_local std::vector<cf32> c2;
        static thread_local std::vector<float> n2, full, hp;
        c2.resize(N); n2.resize(N); full.resize((size_t)N * v);
        blockDeinterleave(p_, odd, cells, n0, c2.data(), n2.data());
        demap(c2.data(), n2.data(), N, p_.mod, p_.hier, full.data());
        const size_t q0 = llrQueue_.size();
        llrQueue_.resize(q0 + (size_t)N * m);
        if (lp_) bitDeinterleaveLp(full.data(), p_.mod, N, llrQueue_.data() + q0);
        else {
            hp.resize((size_t)N * 2);
            for (int i = 0; i < N; i++) { hp[(size_t)i * 2] = full[(size_t)i * v]; hp[(size_t)i * 2 + 1] = full[(size_t)i * v + 1]; }
            bitDeinterleave(hp.data(), kQpsk, N, llrQueue_.data() + q0);
        }
    } else {
        static thread_local std::vector<uint64_t> sent;
        sent.resize(N);
        soft::packCells(p_.mod, cells, n0, N, sent.data());
        const size_t q0 = cells_.size();
        cells_.resize(q0 + N);
        cellDeinterleave(p_, odd, sent.data(), cells_.data() + q0);
    }
    st_.symbols += (uint64_t)B;
    if (B > 1) { blkCells_.clear(); blkN0_.clear(); }
    dm.stop();
    // decode in blocks of 16 symbols (the carry gives the trellis its history)
    if (cells_.size() * m + llrQueue_.size() >= (size_t)Ns * m * 16) process(false);
}

void FecDecoder::process(bool) {
    const int rate = p_.hier && lp_ ? p_.crLp : p_.crHp;
    const int k = CleanViterbi::period(rate);
    const size_t count = p_.hier ? llrQueue_.size() : cells_.size() * bitsPerCell(p_.mod);
    if (!count) return;
    DECT2_STAGE_VAR(qu, "dvbt.quantise");
    // normalise the soft values: the demapper's LLRs scale with 1/noise, the Viterbi works on small integers
    double mean = 0;
    if (!p_.hier) mean = soft::meanLlr(p_.mod, cells_.data(), cells_.size());
    else {   // eight independent partial sums, which the compiler turns into vector additions
        const float* p = llrQueue_.data();
        const size_t n = llrQueue_.size(), n8 = n & ~(size_t)7;
        float acc[8] = {};
        for (size_t i = 0; i < n8; i += 8) for (int j = 0; j < 8; j++) acc[j] += std::fabs(p[i + j]);
        for (int j = 0; j < 8; j++) mean += acc[j];
        for (size_t i = n8; i < n; i++) mean += std::fabs(p[i]);
        mean /= (double)n;
    }
    // The 8-bit Viterbi (NEON, AVX2) takes soft values within +-31 scaled to a mean of 14 (at that scale its bit error rate is the 16-bit decoder's,
    // tests/fec/test_viterbi8_ber.cpp); the exact decoder elsewhere keeps the mean of 22 within +-127.
    // the GPU decodes with the exact decoder's arithmetic (its soft values: the 16-bit scaling); the CPU with the 8-bit one where it has it,
    // except for 64-QAM: its soft values spread far wider (strong outer bits, weak inner ones, more so on a frequency-selective channel), many
    // sit at +-31, and runs of them push every competing path onto the 8-bit floor, so the next weak stretch picks among paths whose order is
    // lost (an echo at -6 dB: 64-QAM 1/2 to 5/6 failed at 32 dB SNR, tests/dvbt/test_dvbt_real.cpp). 64-QAM keeps the exact decoder (AVX2 / SSE2 / NEON).
    static const bool noGpu = getenv("DECT2_NOGPU") != nullptr;
    const bool gpu = computeMode_ == 1 && !noGpu && GpuViterbi::instance().available();   // experimental for DVB-T: only when GPU is chosen (Auto stays on the CPU)
    const bool fast8 = !gpu && p_.mod != k64Qam && fecp::viterbi8x2Available();
    auto viterbi = [&](const std::vector<int8_t>& in, std::vector<uint8_t>& out, long* m) {
        if (gpu && GpuViterbi::instance().decode(in, out, m)) { st_.viterbiOnGpu = true; return; }
        st_.viterbiOnGpu = false;
        Viterbi::decode(in, out, 4, m, fast8);   // (a GPU that fails: the exact CPU decoder, which takes the same soft values)
    };
    const double target = fast8 ? 14.0 : 22.0;
    const float scale = (float)std::min(40.0 * target / 22.0, target / std::max(1e-6, mean));
    const int limit = fast8 ? fecp::kViterbi8Max : 127;

    const size_t had = window_.size();
    window_.resize(had + count + soft::kSlack);
    if (p_.hier) Viterbi::quantise(llrQueue_.data(), count, scale, window_.data() + had, limit);
    else soft::softBits(p_.mod, cells_.data(), cells_.size(), scale, limit, window_.data() + had);
    window_.resize(had + count);
    cells_.clear(); llrQueue_.clear();
    qu.stop();

    if (!st_.phaseLocked) {   // (the window was empty)
        // the puncturing pattern's phase relative to the start of the symbol stream is unknown: pick the best of k
        long bestMetric = -1; int bestPhase = 0;
        for (int ph = 0; ph < k; ph++) {
            DECT2_STAGE_VAR(dp, "dvbt.depuncture");
            std::vector<int8_t> s((count / (size_t)(k + 1) + 1) * (size_t)k * 2 + 16);   // (16 bytes of slack: whole registers are stored)
            s.resize(Viterbi::spread(window_.data(), count, rate, ph, s.data()));
            dp.stop();
            std::vector<uint8_t> b;
            long metric = 0;
            viterbi(s, b, &metric);
            if (ph == 0 || metric > bestMetric) { bestMetric = metric; bestPhase = ph; }
            if (k == 1) break;
        }
        st_.punctPhase = bestPhase;
        st_.phaseLocked = true;
    }
    // the stream of sent values begins with a whole puncturing period (each block starts at a symbol boundary and every symbol holds a whole
    // number of periods, so it goes on from block to block without a gap)
    const size_t per = (size_t)k, skip = !had && st_.punctPhase ? per + 1 - CleanViterbi::valueOf(rate, (size_t)st_.punctPhase) : 0;
    window_.erase(window_.begin(), window_.begin() + (ptrdiff_t)skip);
    const size_t L = 192, kKeep = 2 * L;                            // steps: the last ones of a block are not reliable yet
    const size_t steps = window_.size() / (per + 1) * per;
    size_t to = std::max(next_, steps > L ? steps - L : 0);
    if (aligned_) to = next_ + (to - next_) / 8 * 8;                // whole bytes
    long metric = 0;
    size_t decided = to - next_;                                    // the steps the metric is of
    bool done = false;
    if (gpu) {
        std::vector<int8_t> pairs(2 * steps + 2 * per + 16);
        pairs.resize(Viterbi::spread(window_.data(), steps / per * (per + 1), rate, 0, pairs.data()));
        std::vector<uint8_t> all;
        done = GpuViterbi::instance().decode(pairs, all, &metric);
        if (done) {
            clean_.reset();
            decided = steps;
            dec_.assign((to - next_ + 7) / 8, 0);
            for (size_t i = next_; i < to; i++) dec_[(i - next_) / 8] |= (uint8_t)(all[i] << (7 - (i - next_) % 8));
        }
    }
    st_.viterbiOnGpu = done;
    if (!done) {   // (also for a GPU that fails: the exact CPU decoder, which takes the same soft values)
        DECT2_STAGE("dvbt.walk");
        clean_.shareLong(4, fast8);
        clean_.decode(window_.data(), window_.size(), rate, next_, to, dec_, &metric);
    }
    DECT2_STAGE("dvbt.bytes");
    st_.viterbiMargin = decided ? (double)metric / ((double)decided * 2 * target) : 0;
    const size_t got = to - next_;
    const size_t gone = to > kKeep ? (to - kKeep) / per : 0;        // periods that no later decision needs
    window_.erase(window_.begin(), window_.begin() + (ptrdiff_t)(gone * (per + 1)));
    next_ = to - gone * per;

    if (aligned_) bytes_.insert(bytes_.end(), dec_.begin(), dec_.end());
    else {
        const size_t old = bits_.size();
        bits_.resize(old + got);
        for (size_t i = 0; i < got; i++) bits_[old + i] = dec_[i >> 3] >> (7 - (i & 7)) & 1;
        if (!findSync()) return;
    }
    // whole 12-byte groups (the de-interleaver works on 12 branches)
    const size_t nb = bytes_.size() / 12 * 12;
    if (!nb) return;
    const size_t waiting = after_.size();
    after_.resize(waiting + nb);
    deint_.process(bytes_.data(), after_.data() + waiting, nb);
    bytes_.erase(bytes_.begin(), bytes_.begin() + (ptrdiff_t)nb);
    DECT2_STAGE("dvbt.rs");
    // RS blocks of 204 bytes
    size_t pos = 0;
    while (after_.size() - pos >= 204) {
        uint8_t* blk = &after_[pos];
        if (warm_ > 0) { warm_--; pos += 204; continue; }
        const bool syncByteOk = blk[0] == 0x47 || blk[0] == 0xB8;   // before decoding: is the alignment still right?
        const int r = rsDecode(blk);
        st_.packets++;
        uint8_t pkt[188];
        memcpy(pkt, blk, 188);
        if (r < 0) {
            st_.rsFailed++;
            pkt[1] |= 0x80; // transport_error_indicator
        } else if (r == 0) st_.rsClean++;
        else { st_.rsCorrected++; st_.bytesCorrected += r; }
        // the stream's sync bytes: 0xB8 marks the first packet of a scrambling group
        if (r >= 0 && pkt[0] == 0xB8) { groupIdx_ = 0; haveGroup_ = true; }
        else if (haveGroup_) groupIdx_ = (groupIdx_ + 1) % 8;
        if (haveGroup_) {
            descramblePacket(pkt, groupIdx_);
            if (r < 0) pkt[1] |= 0x80;
            out_.insert(out_.end(), pkt, pkt + 188);
        }
        // lost sync? 0x47/0xB8 expected at the start of every block
        if (r >= 0 && pkt[0] != 0x47) { /* descramble() restored it */ }
        // Lost sync only when the alignment is gone, not merely when blocks fail: through a fade the stream stays aligned and byte 0
        // of a block still reads 0x47 / 0xB8 even when the rest cannot be corrected. A misaligned stream shows one about once in 128
        // blocks, so a long run without one means the bits slipped. Dropping sync on every burst of failed blocks threw away the
        // alignment many times a second on a weak signal, and each new search cost a decoding block (16 symbols) of packets.
        if (r >= 0 || syncByteOk) syncMisses_ = 0;
        else if (++syncMisses_ > 100) { st_.syncLocked = false; aligned_ = false; bits_.clear(); bytes_.clear(); after_.clear(); syncMisses_ = 0; dropCode(); return; }
        pos += 204;
    }
    after_.erase(after_.begin(), after_.begin() + pos);
}

// The bit phase of the bytes and the packet sync, from the decoded bits collected so far. Found: the bytes from the first sync byte on are in
// bytes_, and next_ stands at a byte boundary.
bool FecDecoder::findSync() {
    if (bits_.size() < 8 * 204 * 12) return false;
    int bestOff = -1, bestPos = 0, bestScore = 0;
    for (int off = 0; off < 8; off++) {
        const size_t nbytes = (bits_.size() - off) / 8;
        std::vector<uint8_t> by(nbytes);
        for (size_t i = 0; i < nbytes; i++) { unsigned c = 0; for (int j = 0; j < 8; j++) c = (c << 1) | bits_[off + 8 * i + j]; by[i] = (uint8_t)c; }
        for (int pos = 0; pos < 204; pos++) {
            int score = 0, total = 0;
            for (size_t i = pos; i < nbytes; i += 204) { total++; score += (by[i] == 0x47 || by[i] == 0xB8); }
            if (total >= 8 && score > bestScore) { bestScore = score; bestOff = off; bestPos = pos; }
        }
    }
    if (bestOff >= 0 && bestScore >= 8 && bestScore * 4 >= 3 * ((int)((bits_.size() - bestOff) / 8) / 204)) {
        // everything before the first sync byte goes, so the stream starts on a packet boundary
        const size_t from = (size_t)bestOff + 8 * (size_t)bestPos, whole = (bits_.size() - from) / 8, over = (bits_.size() - from) % 8;
        bytes_.assign(whole, 0);
        for (size_t i = 0; i < 8 * whole; i++) bytes_[i / 8] = (uint8_t)(bytes_[i / 8] << 1 | bits_[from + i]);
        bits_.clear();
        if (over) { next_ -= over; clean_.reset(); }   // the bits of the byte begun are decided again with the rest of it
        aligned_ = true;
        st_.syncLocked = true;
        syncSearches_ = 0;
        deint_ = ConvInterleaver(true);
        warm_ = 12;
        after_.clear();
        return true;
    }
    if (bits_.size() > 8 * 204 * 40) {
        // Nothing found: look further on, keeping only the newest bits. One decoding block brings far more than 20 packets (267 at
        // 64-QAM 3/4 in 8K), so dropping a fixed 20 let the backlog grow without end while the signal could not be decoded: every
        // search scanned all of it (the receiver fell behind the radio within seconds), and the bad bits at the start held the
        // 3-in-4 test back for seconds after the signal had become fine.
        bits_.erase(bits_.begin(), bits_.end() - 8 * 204 * 20);
        // the puncturing phase was picked on the first block, which may have been noise: pick it again about every half second
        // (the pick decodes the block once per phase, so not much more often)
        if (++syncSearches_ >= 32) { syncSearches_ = 0; dropCode(); }
    }
    return false;
}

void FecDecoder::descramblePacket(uint8_t* pkt, int g) {
    // The scrambler restarts every eight packets and runs on through each packet's sync byte, so its output is the same
    // 8 x 188 bytes every time: generate it once.
    static const std::vector<uint8_t> ks = [] {
        std::vector<uint8_t> t(8 * 188, 0);
        unsigned reg = 0xA9;
        auto clock8 = [&] {
            unsigned res = 0;
            for (int i = 0; i < 8; i++) {
                const unsigned fb = ((reg >> 13) ^ (reg >> 14)) & 1;
                reg = ((reg << 1) | fb) & 0x7FFF;
                res = (res << 1) | fb;
            }
            return (uint8_t)res;
        };
        for (int p = 0; p < 8; p++) {
            for (int k = 1; k < 188; k++) t[p * 188 + k] = clock8();
            clock8();
        }
        return t;
    }();
    const uint8_t* key = &ks[(size_t)(g & 7) * 188];
    pkt[0] = 0x47;
    for (int k = 1; k < 188; k++) pkt[k] ^= key[k];
}

void FecDecoder::takePackets(std::vector<uint8_t>& out) {
    out.insert(out.end(), out_.begin(), out_.end());
    out_.clear();
}

} // namespace dvbt
} // namespace dect2
