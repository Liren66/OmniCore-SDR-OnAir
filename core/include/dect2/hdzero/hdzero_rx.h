// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero receiver: samples at any rate in, the 4-bit cell values of whole pictures, status and text packets out. Everything runs inside push().
// Timing comes from the symbol prefix, the carrier and the pilot phase from products of pilots 32 carriers apart, the channel from the scattered pilots,
// the start of a frame from its sync symbol. After lost samples the picture goes on where its place is certain; the rest of it is reported as lost.
#pragma once
#include "hdzero_proto.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/viterbi27_block.h"
#include <functional>
#include <utility>

namespace dect2::hdzero {

struct Picture {
    const Mode* mode = nullptr;
    const uint8_t* cells = nullptr;   // mode->cells() values in filling order, 0 where lost; good until the callback returns
    const uint8_t* reliability = nullptr;   // one for each cell: 10 x its carrier's SNR in dB - 24 but at least 32, 0 where lost; same life as cells
    int sent = 0;                     // cells the transmitter sent (540p60 cuts most pictures short)
    int valid = 0;                    // of these, how many were received
    std::vector<std::pair<int, int>> lost;   // stretches [from, to) that were not received
    bool whole = false;               // nothing lost and the number of symbols is right
    uint64_t number = 0;              // counts sync symbols
};

struct Telemetry {
    enum class State : uint8_t { Searching, TooWide, Locked } state = State::Searching;
    bool narrow = false, swapped = false;
    ModeId mode = ModeId::Unknown;
    double offsetHz = 0;       // of the signal's centre, in the samples as they came
    double clockPpm = 0;       // of the transmitter's symbol clock, against ours
    double merDb = 0;
    int levelRatio = 2;        // outer to inner level of the 16QAM: 2 or 3
    uint64_t symbols = 0, lostSymbols = 0, badPackets = 0, pictures = 0, wholePictures = 0;
    std::vector<cf32> constellation;   // about 512 cells of one symbol, rms 1
};

class Receiver {
public:
    explicit Receiver(double rateHz);
    void push(const cf32* x, size_t n);
    void reset();
    const Telemetry& telemetry() const { return t_; }
    std::function<void(const Picture&)> onPicture;
    std::function<void(const Status&)> onStatus;
    std::function<void(const TextRow&)> onText;

private:
    enum class Kind : uint8_t { Picture, Fill, Sync, Lost };
    struct Found { size_t at = 0; double carriers = 0; int phase = 0; bool swap = false; float prefix = 0; };
    struct Row { int64_t abs; int phase; };
    struct Fit { double turn = 0, delay = 0; float match = 0, gain = 1; };

    bool visible(int band) const;
    float prefix(const cf32* x, size_t n, size_t& at, double& frac);
    bool pilots(const cf32* x, size_t n, int band, Found& f);
    void search();
    void start(int band, const Found& f);
    void lose();
    void track(const cf32* x, size_t n);
    void feed(const cf32* x, size_t n);
    void symbols();
    bool retime();
    Kind symbol();
    Fit fit(const float* hr, const float* hi, const uint8_t* known);
    void interpolate();
    void measure(int phase);
    void link(bool good);
    void frame(Kind k);
    void openFrame(int64_t sync);
    void closeFrame(bool bySync);
    const Mode* identify(int64_t period, int64_t start, int rows) const;

    double rate_;
    Telemetry t_;
    // search
    std::vector<cf32> hold_, nat_;
    size_t want_ = 0, skip_ = 0;
    int fails_ = 0, wideSeen_ = 0;
    std::vector<float> pr_, pi_, med_;
    // tracking
    bool tracking_ = false;
    int band_ = 0;             // 0 wide, 1 narrow
    ExactResampler rs_, look_[2];   // of the tracking, and of the search in both bands (kept: a new filter bank costs more than a search)
    double step0_ = 1, ppm_ = 0, tau_ = 0, tauSum_ = 0, phase_ = 0, turn_ = 0;   // delay in samples, carrier phase at pos_ and its turn a sample
    int halfIn_ = 16, tauN_ = 0;
    int64_t natBase_ = 0;      // number of nat_[0]
    int64_t pos_ = 0;          // number of the first sample of the next symbol
    int64_t abs_ = 0;          // number of the symbol; its pilot phase is -abs_ mod 4
    std::vector<std::pair<int64_t, int64_t>> damage_;   // stretches of zeros in the input, in resampled samples
    int boot_ = 0, lostRun_ = 0, badRun_ = 0, sinceMeasure_ = 0;
    bool measured_ = false, clockGap_ = false;
    float noise_ = 1, h2_ = 1;   // noise share of the pilots in the last symbol and the mean channel power
    float power_ = 0, err_ = 0, e2_ = 0, e3_ = 0;
    alignas(32) float re_[kFft], im_[kFft], yr_[kCarriers], yi_[kCarriers], hr_[kCarriers], hi_[kCarriers], iw_[kCarriers], xr_[kCarriers], xi_[kCarriers], pilR_[kCarriers], pilI_[kCarriers];
    uint8_t seen_[kCarriers];
    // data link
    dsp::BlockViterbi27 viterbi_;
    LinkDeframer deframer_;
    std::vector<int8_t> soft_;
    std::vector<uint64_t> words_;
    std::vector<uint8_t> bits_;
    std::vector<Packet> packets_;
    int statusFormat_ = -1;
    // frame
    bool open_ = false, startLost_ = false, pendingLost_ = false;
    int64_t sync_ = -1, lastSync_ = 0;   // sync_ -1: the frame is open but its sync symbol was not heard
    int fillRun_ = 0;
    int64_t gapAt_ = -1;       // the first symbol after a gap of unknown length (known only modulo 4)
    std::vector<Row> rows_;
    std::vector<uint8_t> rowCells_, picture_, rowRel_, rel_;
    std::vector<int64_t> lostAbs_;
    uint64_t number_ = 0;
};

} // namespace dect2::hdzero
