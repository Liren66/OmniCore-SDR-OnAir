// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero test signal. Nothing is transmitted: the samples only exist in memory or in a file. The caller gives the 4-bit values of the cells of each
// picture and packets for the data link; frames, pilots, scrambling and the faults of a real path are added here.
// Not known from any description and chosen here: where the few fill symbols inside a picture stand (spread evenly) and the values of unused cells.
#pragma once
#include "hdzero_proto.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/fftutil.h"
#include <deque>
#include <functional>
#include <random>

namespace dect2::hdzero {

struct GenConfig {
    ModeId mode = ModeId::P720x60;
    double rateHz = 40e6;            // of the output
    double levelRatio = 2;           // outer to inner level of the 16QAM
    double offsetHz = 0;             // on top of the one carrier by which real transmitters sit high
    double centreCarriers = 1;
    double clockPpm = 0;             // the transmitter's symbol clock
    double echoDb = -200, echoUs = 0.6, echoTurns = 0.3;   // level, delay and phase of a second path
    double snrDb = 200;              // noise in the occupied band against the signal in it
    bool swapIq = false;
    uint32_t seed = 1;
};

class Generator {
public:
    using CellSource = std::function<void(uint64_t picture, std::vector<uint8_t>& cells)>;   // fills cells (its size is right already)
    Generator(const GenConfig& c, CellSource src);
    void queue(const Packet& p);               // idle blocks go out while there is nothing
    void next(std::vector<cf32>& out);         // appends about one frame of samples (rms 1 of the signal)
    const Mode& mode() const { return m_; }
    int cellsSent(uint64_t picture) const { return m_.id == ModeId::P540x60 && picture % 3 ? m_.cells() - 15 * m_.cellsPerUnit : m_.cells(); }   // 540p60 cuts pictures short
private:
    enum class Kind { Picture, Fill, Sync };
    void symbol(Kind k, std::vector<cf32>& out);
    int linkBit();
    GenConfig c_;
    const Mode& m_;
    CellSource src_;
    Fft fft_{kFft};
    std::mt19937 rng_;
    ExactResampler rs_;
    std::vector<uint8_t> cells_;
    size_t at_ = 0, end_ = 0;        // the next cell of the picture, and where it ends
    uint64_t frame_ = 0;
    int phase_ = 0;
    std::deque<uint8_t> bytes_;
    std::array<uint8_t, 16> block_{};
    int blockBit_ = kBlockBits, place_ = 0;
    unsigned code_ = 0;
    std::vector<cf32> native_, tail_;
    double nco_ = 0;
    float scale_;
};

} // namespace dect2::hdzero
