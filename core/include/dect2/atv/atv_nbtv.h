// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Narrow Bandwidth Television (NBTV) and mechanical television: a picture of a few dozen lines whose video fits in the audio band.
// The NBTV Association's 32-line standard (after Baird's 30-line service of the 1930s): 32 lines, 12.5 pictures a second (400 lines a second),
// scanned vertically (each line runs from the top of the picture to the bottom, the lines follow each other from left to right), aspect
// ratio 2:3 (width : height), a synchronising pulse below black at the start of every line. Generic mechanical television is the same with
// another line count (24 to 240) and picture rate, scanned vertically or horizontally.
//
// The video is a baseband audio-rate signal: sync = 0, black = 0.3, white = 1 (sound-card files carry it as -1 .. +1, usually AC coupled).
// Off air it is the audio of an AM or narrow FM broadcast or amateur transmission; the receiver demodulates it (AtvNbtvRadio) and the decoder
// (AtvNbtvDecoder) finds line and picture sync and makes the picture. The picture sync used here is the line sync pulse of the first line of each
// picture lengthened to three times its width (the NBTVA standard leaves the frame sync to the equipment; a decoder without one still runs and
// only loses the position of the first line).
#pragma once
#include "atv_tel.h"
#include "dect2/common/ring.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

constexpr int kNbtvMaxLines = 1000;

// Colour (OnAir's own way, there never was a standard): components side by side in time, as MAC did. The active part of every line carries the
// luminance squeezed into its first 58 %, then U and V (each a third of the detail along the line) in 19 % each, with a gap at the neutral level
// before both. Everything stays in the video band, so it goes through AM, FM, USB, LSB and VSB alike; for the same detail the video needs 1 / 0.58
// of the bandwidth. The chroma level is halfway between black and white for no colour. A colour picture says so with a longer picture sync pulse
// (NbtvFormat::frameSyncLen), which switches the receiver over by itself.
constexpr double kNbtvColY = 0.58, kNbtvColGap = 0.02, kNbtvColC = 0.19;
constexpr double kNbtvColURange = 0.872, kNbtvColVRange = 1.232;   // U and V of saturated colours, end to end: they fill black to white

// How a camera or file of another shape is put into the picture: cut to fill it, whole with black bars, or whole and squeezed to its shape
enum NbtvFit { kNbtvFitCrop = 0, kNbtvFitBars = 1, kNbtvFitSqueeze = 2 };

// The modulation of the picture carrier: AM (carrier at its lowest at the sync tip), narrow or wide FM, and the single and vestigial sideband
// forms of AM, with the carrier sent: USB / LSB keep one sideband (and a sliver of the other round the carrier), VSB keeps the upper one and a
// part of the lower one (the vestige).
enum NbtvMod { kNbtvAm = 0, kNbtvFm = 1, kNbtvUsb = 2, kNbtvLsb = 3, kNbtvVsb = 4, kNbtvModCount };
const char* nbtvModName(int mod);   // "AM", "FM", "USB", "LSB", "VSB"

// The decoder's settings by hand. Everything is automatic by default; a signal the automatic sync cannot hold can be locked with these.
struct NbtvManual {
    bool hSync = true;            // false: no line sync; the lines run free at the format's line rate (and the line length trim)
    bool vSync = true;            // false: no picture sync; the picture wraps every `lines` lines
    int polarity = 0;             // 0 found by the decoder, 1 as received, -1 turned over (invert video)
    float syncLevel = -1;         // the slicer: < 0 automatic (15 % up from the sync tips), else this share of the way from the tips to the top (0.02 .. 0.9)
    double lineTrimPpm = 0;       // line length: the nominal line period scaled by (1 + ppm / 1e6), -50000 .. 50000
    int colour = 0;               // 0 found by the picture sync pulse, 1 colour, -1 black and white
    bool halfFrames = false;      // show every other picture (slow computers and phones)
};

// The radio side of the NBTV / any-raster receiver
struct NbtvRadioOpts {
    int mod = kNbtvAm;            // NbtvMod
    double devHz = 5000;          // FM: peak deviation
    bool follow = true;           // AM, USB, LSB, VSB: the carrier is found (within +-50 kHz) and followed; false: it is expected at bfoHz
    double bfoHz = 0;             // follow off: the carrier this far from the centre (fine tune, -2000 .. 2000 Hz)
    double inBandHz = 0;          // the filter on the kept sideband: <= 0 the video bandwidth of the format
    double oppBandHz = -1;        // the filter on the other sideband: < 0 by modulation (AM, FM: the same as the kept side; USB / LSB 5 % of the
                                  // video bandwidth, VSB 20 %); a smaller value than inBandHz is the asymmetric filter (AM too)
};

struct NbtvFormat {
    int lines = 32;               // lines per picture (24 .. 1000: NBTV, mechanical and any raster the user sets)
    double frameHz = 12.5;        // pictures a second
    double aspect = 2.0 / 3;      // picture width / height
    bool vertical = true;         // lines run top to bottom (and follow each other left to right); false: left to right, top to bottom
    double syncFrac = 0.06;       // line sync pulse, share of a line
    double frameSyncMul = 3;      // the first line's sync pulse is this many times as long
    double porchFrac = 0.03;      // black after the sync pulse (the level reference), share of a line
    double endFrac = 0.01;        // black before the next sync pulse
    double blackLevel = 0.3;      // sync 0, white 1
    bool colour = false;          // sent in colour (kNbtvColY ...); the receiver finds it by itself

    double lineHz() const { return lines * frameHz; }
    // samples along a line in the picture (the picture is `lines` wide and this high when vertical)
    int alongLine() const { const double a = vertical ? lines / aspect : lines * aspect; return a < 8 ? 8 : (int)(a + 0.5); }
    double activeFrac() const { return 1.0 - syncFrac - porchFrac - endFrac; }
    double activeStartFrac() const { return syncFrac + porchFrac; }
    double videoBwHz() const { return 0.5 * lineHz() * alongLine() / activeFrac() / (colour ? kNbtvColY : 1.0); }   // the highest frequency the pixels along a line need
    int chromaAlong() const { const int c = (int)(alongLine() * kNbtvColC / kNbtvColY + 0.5); return c < 2 ? 2 : c; }   // samples of U and of V along a line
    // the first line's sync pulse, in line sync pulses: colour is told from black and white by it (a very long line sync leaves no room for four)
    double frameSyncTimes(bool col) const { return !col ? frameSyncMul : syncFrac <= 0.15 ? frameSyncMul + 1 : frameSyncMul - 0.5; }
    double frameSyncLen() const { return syncFrac * frameSyncTimes(colour); }
    std::string name() const;     // "NBTV 32 lines 12.5/s" or "mechanical 60 lines 25/s"
    bool valid() const { return lines >= 24 && lines <= kNbtvMaxLines && frameHz >= 1 && frameHz <= 60 && aspect > 0.1 && aspect < 10; }
};
NbtvFormat nbtvStandard();                                   // the NBTVA 32-line standard
NbtvFormat nbtvMechanical(int lines, double frameHz);         // the same scanning with another line count and rate
double nbtvWidthHz(const NbtvFormat& f, bool fm, double devHz = 5000);   // the width on the air: both sidebands of the picture, with FM the deviation too
double nbtvWidthHz(const NbtvFormat& f, const NbtvRadioOpts& o);          // the same for any modulation (one sideband and the other's filter for USB, LSB and VSB)

// The named mechanical / narrow-bandwidth systems the interface offers in one list (each is a separate system, not a point on a 24 .. 240 scale).
// The line counts are the historical ones; the picture rate is the usual one for the system (12.5 a second unless the system ran faster).
// Systems with a different scanning (the 45-line interlaced one) are not in the list.
struct NbtvSystem { const char* name; int lines; double frameHz; };
const NbtvSystem* nbtvSystems(int& count);

// The test picture: pattern 0: the top part is luminance bars across the lines (the luminances of the EBU colour bars, white to black), the
// bottom part a grey ramp along the lines (black at the top, white at the bottom of the picture); 1: bars only; 2: ramp only; 3: a chess
// board of 8 x 6 squares; 4: a grey ramp across (black on the left, white on the right).
// x: 0..1 across the picture, y: 0..1 down it. Returns the luminance 0..1.
float nbtvTestPicture(int pattern, double x, double y);
void nbtvTestColour(int pattern, double x, double y, float& u, float& v);   // the same picture's colour: the bars are the EBU colour bars, the rest is neutral

// ---- the video as a sound signal
constexpr int kNbtvPictureCard = 5;   // the picture number of the analog TV test card (0 .. 4: nbtvTestPicture)

class AtvNbtvGen {
public:
    AtvNbtvGen(const NbtvFormat& f, double rate, int pattern = 0);
    const NbtvFormat& format() const { return f_; }
    // the next n samples of video (sync 0, black 0.3, white 1)
    void generate(float* out, size_t n);
    // the video level at time t seconds from the start (the generator is a function of time)
    float at(double t) const;
    // a live picture (camera, file) in place of the test picture; the same source as AtvGenConfig::pullVideo, its middle is cut to the tall frame
    void setSource(std::function<bool(double t, int w, int h, float* y, float* u, float* v)> pull, std::function<double()> aspect) { pull_ = std::move(pull); aspect_ = std::move(aspect); }
    void setFit(int fit) { fit_ = fit; }   // NbtvFit, for the live picture and the test card
    // a line of text (a callsign) in white on a black band near the bottom of the picture, over the test picture or the live one; empty: none
    void setText(const std::string& t) { text_ = t.substr(0, 24); }
private:
    float textAt(double px, double py, float Y) const;
    std::string text_;
    void grab(int64_t frame);
    std::function<bool(double, int, int, float*, float*, float*)> pull_;
    std::function<double()> aspect_;
    int64_t picFrame_ = -1;
    int picW_ = 0, picH_ = 0;        // 0: the test picture
    int fit_ = kNbtvFitCrop;
    double fx0_ = 0, fx1_ = 1, fy0_ = 0, fy1_ = 1;   // where the live picture sits in the frame (kNbtvFitBars)
    std::vector<float> picY_, picU_, picV_;
    NbtvFormat f_;
    double rate_;
    int pattern_;
    uint64_t n_ = 0;
};

// ---- the video on a radio carrier, as IQ: AM (carrier 15 % at the sync tip, 100 % at white) or narrow FM (the sync tip at -dev, white at +dev)
struct NbtvRfConfig {
    NbtvFormat fmt;
    double rate = 1e6;
    bool fm = false;
    int mod = -1;                 // NbtvMod; -1: AM or FM from `fm`
    double oppBandHz = -1;        // USB, LSB, VSB: the other sideband kept up to this (< 0 by modulation, as NbtvRadioOpts)
    double devHz = 5000;          // FM: peak deviation
    double cfoHz = 0;
    double cnrDb = 40;            // carrier to noise in 2 * the video bandwidth; 100 and above: no noise
    double level = 0.4;
    int pattern = 0;
    uint64_t seed = 1;
    std::function<bool(double t, int w, int h, float* y, float* u, float* v)> pullVideo;   // a live picture; empty: the test picture
    std::function<double()> pullAspect;
    int fit = kNbtvFitCrop;       // NbtvFit
    std::string text;             // a line of text over the picture (AtvNbtvGen::setText)
};
class AtvNbtvRfGen {
public:
    explicit AtvNbtvRfGen(const NbtvRfConfig& c);
    ~AtvNbtvRfGen();
    void generate(cf32* out, size_t n);
    const NbtvRfConfig& config() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// ---- the decoder: audio-rate video in, pictures out
struct NbtvStatus {
    bool lineLocked = false, frameLocked = false;
    bool colour = false;          // the picture is decoded in colour
    double lineHz = 0;            // measured
    double lineErrPpm = 0;        // against the format
    float syncQuality = 0;        // share of lines whose pulse came where it was expected
    uint64_t lines = 0, frames = 0;
    float snrDb = 0;              // the video against the noise on the sync tips
    std::vector<float> lineWave;  // one line, 256 points, normalised (sync 0, black 0.3, white 1)
};

class AtvNbtvDecoder {
public:
    AtvNbtvDecoder();
    ~AtvNbtvDecoder();
    void configure(double rate, const NbtvFormat& f);
    void setManual(const NbtvManual& m);   // takes effect at once (the line search starts again)
    void reset();
    // any number of samples; the polarity is found by itself (sync pulses are the lowest level; an inverted signal is turned round)
    void process(const float* x, size_t n);
    std::function<void(std::shared_ptr<const AtvFrame>)> frameReady;
    std::function<void(const std::string&)> log;
    NbtvStatus status() const;
    const NbtvFormat& format() const;
    bool colour() const;          // the signal is (or is set to be) in colour: AtvNbtvRadio widens its filter for it
    // the size of the pictures: `lines` x alongLine() samples (vertical scan: lines are columns), each scaled up by scale() in both directions
    int scale() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// ---- the radio side: AM or narrow FM from IQ (the transmitter near the centre of the input, within +-60 kHz), audio out at about 4 times the
// video bandwidth, then the decoder
class AtvNbtvRadio {
public:
    AtvNbtvRadio();
    ~AtvNbtvRadio();
    void configure(double fs, const NbtvFormat& f, bool fm, double devHz = 5000);
    void configure(double fs, const NbtvFormat& f, const NbtvRadioOpts& o);
    float bfoLock() const;         // AM, USB, LSB, VSB: 0 .. 1, how much of the signal is the carrier standing still at the detector (below 0.5: not held)
    double carrierHz() const;      // where the picture carrier is, from the centre of the input
    const NbtvFormat& format() const;   // the format in use, colour as found
    void reset();
    void process(const cf32* x, size_t n);
    AtvNbtvDecoder& decoder();
    double audioRate() const;
    float carrierDbfs() const;     // AM: the carrier level; FM: the signal level
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2
