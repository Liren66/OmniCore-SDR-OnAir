// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PALplus (ETS 300 731): a 16:9 picture of 576 lines inside a PAL signal that an ordinary 4:3 set shows as a letterbox of 430 lines.
//   * The vertical detail the letterbox cannot hold travels in the black bars (144 lines) as the "helper": companded, on the colour subcarrier in the
//     phase of U, around black level, so an ordinary set shows next to nothing of it. Letterbox and helper are the two halves of a filter bank that
//     gives the 576 lines back.
//   * Motion Adaptive Colour Plus: a line and the line 312 later carry the subcarrier in opposite phase. What is above 3 MHz (fine luminance and
//     colour) is made the same on both, so adding them gives the luminance and subtracting them the colour, without the one leaking into the other.
//     Where the colour moves (camera pictures only) the coarse luminance and the plain colour are sent instead.
//   * Line 23 says what is used (EN 300 294: b4 film, b5 Colour Plus, b6 helper) and carries a reference burst; line 623 a black and a white level.
// In film mode both fields are the same instant and the filters run over the lines of the frame, in camera mode over the lines of each field.
// Colour Plus is also used without the letterbox, on a full 4:3 or 16:9 picture (b5 without b6).
//
// Rows here are the 288 rows of each field: row k is line 23 + k of the first field and line 336 + k of the second. Luminance 0 (black) .. 1 (white);
// U and V as in PAL (0.493 (B - Y), 0.877 (R - Y)), at every second pixel; the helper in units of its largest value (1 = 150 mV).
#pragma once
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {

constexpr int kPlusRows = 288;
constexpr int kAtvWssBox169 = 0b1101;                       // the aspect bits a PALplus signal sends
constexpr int kPlusFilm = 1, kPlusColour = 2, kPlusHelper = 4;   // bits 4, 5 and 6 of the signalling, as atvWssElements() takes its flags

enum class PlusRow { Blank, Picture, Helper };
PlusRow plusRowKind(int field, int k);
int plusHelperIndex(int field, int k);                      // 0 .. 71 for a helper row, else -1

// The compander of the helper, 0 .. 109 (8-bit steps of luminance) each way; film mode sends the helper twice as strong
double plusCompand(double x, bool film);
double plusExpand(double y, bool film);

// Taps of a symmetric filter (the centre first, then one side) designed for the rate `from`, for the same response at the higher rate `to`; sum 1
std::vector<float> plusTapsAt(const std::vector<double>& half, double from, double to);

// Luminance, 576 lines <-> letterbox and helper. Planes of kPlusRows rows a field, w samples a row; the rows of the other kind are left alone.
void plusSplitLuma(const float* const src[2], int w, bool film, float* const box[2], float* const helper[2]);
void plusJoinLuma(const float* const box[2], const float* const helper[2], int w, bool film, float* const dst[2]);

// ---- the transmitter's side
class AtvPlusEncoder {
public:
    AtvPlusEncoder(int w, double pixelRate);                // w pixels a line (even), pixelRate in Hz
    ~AtvPlusEncoder();
    // The two fields of a 16:9 picture (kPlusRows rows of w samples a field, U and V too) are replaced by the letterbox ones; the bars are black.
    void encode(float* const y[2], float* const u[2], float* const v[2], bool film);
    // One helper row as composite video, added to out: count samples, the first u0 us after the line start, dt us apart. phase is the angle of the
    // subcarrier (that of U) at that first sample; startUs, activeUs the active line; earlyUs: the envelope is sent this much earlier.
    void helperLine(int field, int k, double phase, double fscHz, double startUs, double activeUs, double earlyUs, double u0, double dt, int count, float* out);
    // The reference burst in line 23: the largest negative helper value from 51 us on, for 48 cycles
    void referenceBurst(double phase, double fscHz, double u0, double dt, int count, float* out);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// ---- the receiver's side
class AtvPlusDecoder {
public:
    AtvPlusDecoder(int w, double pixelRate);
    ~AtvPlusDecoder();
    // A picture row: the luminance (with Colour Plus: the composite video, the subcarrier still in it), and U and V without delay line averaging
    void row(int field, int k, const float* y, const float* u, const float* v);
    void helperRow(int field, int k, const float* h);
    // Works on the rows given since the last call (a missing row keeps what it had). flags: kPlusFilm ...; helperGain 0 leaves the helper out
    // (a noisy signal). False when too few rows came: nothing was made.
    bool decode(int flags, float helperGain);
    // the picture: row k of the field, w values of luminance, w / 2 of U and V
    const float* y(int field, int k) const;
    const float* u(int field, int k) const;
    const float* v(int field, int k) const;
    float movingShare() const;                              // the share of the last picture whose colour was taken as moving
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// The kernel that turns the video samples around a pixel, mixed down by the subcarrier, into the helper: the demodulator's low-pass and the filter
// that lifts what the transmitter lowered, for `phases` steps between two samples (phases + 1 rows of `taps` values; taps is set)
std::vector<float> plusHelperKernel(double rate, int phases, int& taps);

} // namespace dect2
