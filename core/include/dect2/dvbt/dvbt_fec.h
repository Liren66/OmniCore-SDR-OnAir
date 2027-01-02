// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T receive-side channel decoder: equalised data cells in, MPEG transport stream packets out.
#pragma once
#include "clean_viterbi.h"
#include "dvbt.h"
#include <cstdint>
#include <vector>

namespace dect2 {
namespace dvbt {

struct FecStats {
    uint64_t packets = 0, rsClean = 0, rsCorrected = 0, rsFailed = 0, bytesCorrected = 0;
    uint64_t symbols = 0;
    bool phaseLocked = false, syncLocked = false;
    int punctPhase = 0;
    double viterbiMargin = 0;     // normalised path metric of the last block (1 = noiseless)
    bool viterbiOnGpu = false;    // the last block's Viterbi ran on the GPU (GpuViterbi), not on the CPU
};

class FecDecoder {
public:
    void configure(const Params& p);
    void reset();
    // Hierarchical modes: decode the low-priority stream instead of the high-priority one (resets the decoder when it changes)
    void setLowPriority(bool lp) { if (lp != lp_) { lp_ = lp; reset(); } }
    bool lowPriority() const { return lp_; }
    // One OFDM symbol's data carriers in carrier order (1512 / 3024 / 6048), with the noise variance of each; symIdx 0..67, frameIdx 0..3
    // (the in-depth interleaver of the 2K mode needs the frame: its blocks of four symbols alternate across the frames)
    void pushSymbol(const cf32* cells, const float* n0, int symIdx, int frameIdx = 0);
    // Appends the 188-byte packets decoded so far (transport_error_indicator set on packets RS could not repair)
    void takePackets(std::vector<uint8_t>& out);
    const FecStats& stats() const { return st_; }
    const Params& params() const { return p_; }
    // Where the Viterbi runs: 0 CPU, 1 GPU when there is one (experimental for DVB-T), 2 automatic (the CPU for DVB-T for now). The GPU decoder (GpuViterbi, Metal)
    // gives the exact 16-bit decoder's bits; the CPU uses the 8-bit two-run decoder where it has NEON. DECT2_NOGPU=1 keeps it on the CPU.
    void setComputeMode(int m) { computeMode_ = m; }

private:
    int computeMode_ = 2;
    void process(bool flush);
    Params p_;
    bool lp_ = false;
    FecStats st_;
    std::vector<uint64_t> cells_;          // cells not yet decoded, de-interleaved (core/src/dvbt/dvbt_soft.h)
    std::vector<float> llrQueue_;          // the same of the hierarchical modes: the LLRs of the coded bits
    std::vector<cf32> blkCells_;           // in-depth interleaver: the symbols of the block so far
    std::vector<float> blkN0_;
    bool blkOdd_ = false;
    std::vector<int8_t> window_;           // soft values as they were sent, from the start of a puncturing period on: the last ones of the block before, and the new ones behind them
    size_t next_ = 0;                      // the step of window_ to decide next
    CleanViterbi clean_;
    std::vector<uint8_t> dec_;             // what the last block gave, eight bits to a byte
    std::vector<uint8_t> bits_;            // decoded info bits, one to a byte, while the packet sync is being looked for
    std::vector<uint8_t> bytes_;           // from the packet sync on: the byte stream waiting for the outer de-interleaver
    bool aligned_ = false;                 // the byte boundary and the packet sync are known
    std::vector<uint8_t> after_;           // after the outer de-interleaver, waiting for 204-byte blocks
    ConvInterleaver deint_{true};
    int groupIdx_ = 0;
    bool haveGroup_ = false;
    int warm_ = 0;                         // blocks still to discard while the de-interleaver fills
    std::vector<uint8_t> out_;
    int syncMisses_ = 0, syncSearches_ = 0;
    void dropCode();                       // forgets the code stream: the next block starts it again with the search for the puncturing phase
    bool findSync();
    void descramblePacket(uint8_t* pkt, int g);
};

} // namespace dvbt
} // namespace dect2
