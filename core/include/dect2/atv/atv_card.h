// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The analog TV test card: EBU colour bars, grey ramp and staircase, multiburst, resolution wedge, checkerboard, a circle, the text
// ONAIR TEST, a moving box, a running clock and a frame counter. The tests around them: black and white blocks along the edges with arrows in
// the corners (overscan, centring) and a grid on the background (geometry); near-black bars (black level: below black, black, just above) and
// a 2T pulse with a bar (ringing, smearing); skin tone, red and blue patches; a strip with one cell lit per frame (dropped or repeated frames),
// a hand sweeping round the circle (smooth motion), the field number (1 or 2: interlace) and a white flash at each whole second, when the
// sound's sync beep sounds (atv_gen.h sound 5). Drawn at the picture size of the format (768 x 576 or 640 x 480) as
// luma and colour-difference planes (E'Y, E'U, E'V in the units of BT.470: Y 0..1, U and V the weighted differences).
// The picture is band-limited the way a 5 MHz video chain would: the generator can send it as it is.
#pragma once
#include "atv_std.h"
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 {

constexpr double kAtvSyncFlashSec = 0.08;   // the sync flash and beep: this long after each whole second (two frames at 25 a second)

struct AtvMbPacket { double startUs, endUs, mhz; };   // a burst of sine in the luminance, drawn by the generator at the sample rate

class AtvCard {
public:
    // pattern: 0 the test card, 1 EBU colour bars only, 2 grey ramp only. title: the ident on the card (empty: "ONAIR TEST")
    AtvCard(const AtvFormat& f, int pattern = 0, std::string title = {});
    int width() const { return w_; }
    int height() const { return h_; }
    // The visible lines of one field (0 = first, 1 = second) at time t seconds: fieldRows rows of width() floats in each plane
    void renderField(int field, double t, uint64_t frameNo, float* y, float* u, float* v) const;
    // Both fields as one frame (rows interleaved), as RGBA8; field 0 is rendered at time t, field 1 one field later (what a camera does)
    void referenceFrame(double t, uint64_t frameNo, std::vector<uint8_t>& rgba) const;
    // multiburst: the frame rows it occupies and its packets (the picture holds a flat 0.5 there)
    bool inMultiburst(int frameRow) const { return mbRow0_ >= 0 && frameRow >= mbRow0_ && frameRow < mbRow1_; }
    const std::vector<AtvMbPacket>& multiburst() const { return mb_; }
    // where the colour bars are (frame rows and columns), for tests
    // the frame strip, the sync flash and the field number (frame coordinates), for tests and the receiver's checks
    void stripArea(int& x0, int& x1, int& y0, int& y1, int& cells) const { x0 = stripX0_; x1 = stripX1_; y0 = stripY0_; y1 = stripY1_; cells = stripCells_; }
    void flashArea(int& x0, int& x1, int& y0, int& y1) const { x0 = flashX0_; x1 = flashX1_; y0 = flashY0_; y1 = flashY1_; }
    void barsArea(int& x0, int& x1, int& y0, int& y1) const { x0 = barX0_; x1 = barX1_; y0 = barY0_; y1 = barY1_; }
    void rampArea(int& x0, int& x1, int& y0, int& y1) const { x0 = rampX0_; x1 = rampX1_; y0 = rampY0_; y1 = rampY1_; }

private:
    struct Canvas;
    void buildStatic();
    void drawDynamic(Canvas& c, double t, uint64_t frameNo) const;
    AtvFormat f_;
    int pattern_;
    int w_, h_;
    std::vector<float> sy_, su_, sv_;      // the static picture, h_ x w_
    std::vector<float> lpY_, lpC_;         // the video-band filters used on the dynamic parts
    int mbRow0_ = -1, mbRow1_ = -1;
    std::vector<AtvMbPacket> mb_;
    int barX0_ = 0, barX1_ = 0, barY0_ = 0, barY1_ = 0, rampX0_ = 0, rampX1_ = 0, rampY0_ = 0, rampY1_ = 0;
    // the moving box track and the clock strip (frame coordinates)
    int trackX0_ = 0, trackX1_ = 0, trackY0_ = 0, trackY1_ = 0, clockY0_ = 0, clockY1_ = 0, boxSize_ = 0;
    int stripX0_ = 0, stripX1_ = 0, stripY0_ = 0, stripY1_ = 0, stripCells_ = 25;   // one cell lit per frame
    int flashX0_ = 0, flashX1_ = 0, flashY0_ = 0, flashY1_ = 0;                     // white for kAtvSyncFlashSec after each whole second
    int fieldX0_ = 0, fieldX1_ = 0, fieldY0_ = 0, fieldY1_ = 0;                     // the field number
    double circX_ = 0, circY_ = 0, circR_ = 0;                                       // the circle the hand sweeps round
    int textScale_ = 3;
    std::string label_;
    std::string title_;
};

} // namespace dect2
