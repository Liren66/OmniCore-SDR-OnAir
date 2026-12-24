// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV test signal: a live test card (colour bars, grey ramp, multiburst, a moving box, a running clock, the text ONAIR TEST) as composite
// video with the timing and levels of the chosen system (BT.470-6), amplitude modulated with a negative vision carrier through a
// vestigial-sideband filter, plus an FM sound carrier that plays a 1 kHz tone with short interruptions or a melody.
// Nothing is transmitted: the samples exist in memory or in a file.
//
// What SynthConfig carries for this mode (engine standard code 10):
//   snrDb      carrier-to-noise ratio: the peak (sync tip) vision carrier against the noise in 5 MHz; 100 and above = no noise
//   cfoHz      the whole signal is shifted by this much (the receiver has to find the carrier)
//   sroPpm     sample clock error of the "radio"
//   echoDb     0 = no ghost, otherwise a ghost this many dB below the signal; delay modeVal[2] us (default 1.5), carrier phase modeVal[3] degrees
//   modeOpt[0] system (13 to 15: NBTV and FM-ATV; 16: 525 lines with the 4.43 MHz subcarrier; 17 ..: 441 Germany, 441 France, 455, 375, 441 USA, 343 USA,
//   343 Moscow, 567): 0 B/G (8 MHz channel), 1 B (7 MHz), 2 I, 3 D/K, 4 M, 5 N, 6 A (405 lines), 7 C, 8 E (819 lines: 20 Msps), 9 H, 10 K', 11 L,
//              12 L'; 13 NBTV / mechanical television on AM, 14 the same on narrow FM (atv_nbtv.h): then modeOpt[1] is the line count (0 = 32),
//              modeVal[0] the pictures a second (0 = 12.5), modeOpt[2] the picture (0 .. 4, nbtvTestPicture); the carrier is at the centre plus
//              cfoHz. With 13: modeOpt[8] the modulation (0 AM, 2 USB, 3 LSB, 4 VSB: NbtvMod), modeOpt[9] 1 = lines across at 4:3 (any raster).
//              modeOpt[10] 1 = in colour (atv_nbtv.h kNbtvColY), with 13 and 14
//   modeOpt[1] colour: 0 the usual one for the system (PAL, NTSC for M), 1 PAL, 2 NTSC, 3 SECAM, 4 none (monochrome)
//   modeOpt[2] picture: 0 test card, 1 colour bars, 2 grey ramp
//   modeOpt[3] sound: 0 1 kHz tone with short interruptions, 1 melody, 2 unmodulated carrier, 3 no sound carrier, 4 continuous 1 kHz tone,
//              5 sync beep (kAtvSyncFlashSec of 1 kHz after each whole second, with the test card's flash);
//              plus 8 times the second sound system: 1 A2 stereo, 2 A2 dual, 3 A2 mono, 4 NICAM stereo, 5 NICAM dual mono (atv_sound2.h)
//   modeOpt[4] hum: 0 off, 1 50 Hz, 2 60 Hz (level modeVal[0] percent of the carrier, default 4)
//   modeOpt[5] 1 = no group-delay pre-correction of the colour (BT.470 Table 3 item 14: 170 ns)
//   modeOpt[6] 1 = the transmitter already has the Nyquist slope (a modulator with a SAW filter) instead of a flat vestigial region
//   modeOpt[7] 1 = no black-level setup in the 525-line systems (Japan); with SECAM instead: how the lines are identified, 0 both (the subcarrier at its rest
//              frequency on the back porch of every line, and the 9 lines of field identification signals), 1 the back porch only, 2 the field lines only
//   modeVal[1] sync compression in percent: the sync pulses lose this share of their height
#pragma once
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_nbtv_sound.h"
#include "dect2/engine/mode_synth.h"
#include "atv_std.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct AtvGenConfig {
    int sys = kAtvG;
    int colour = kAtvPal;
    double rate = 10e6;           // output sample rate
    double cnrDb = 40;            // 100 and above: no noise
    double cfoHz = 0;
    double sroPpm = 0;
    double echoDb = 0, echoDelayUs = 1.5, echoPhaseDeg = 0;
    double syncCompression = 0;   // 0 .. 0.9
    double humPct = 0, humHz = 50;
    int sound = 0;                // see above
    // second sound: 0 none, 1 A2 stereo, 2 A2 dual, 3 A2 mono with its pilot (B/G and D/K), 4 NICAM-728 stereo, 5 NICAM-728 two mono channels (atv_sound2.h);
    // 6 BTSC stereo, 7 BTSC second programme, 8 EIAJ stereo, 9 EIAJ two languages (525 lines, atv_mts.h);
    // 10 A2 stereo and 11 A2 dual as in Korea (M), 12 and 13 A2 stereo of D/K1 and D/K3.
    // The tones are 1 kHz (left, sound A) and 1.5 kHz (right, sound B); a melody, a file or the microphone goes to both channels. In a synth the value is modeOpt[3] / 8.
    int sound2 = 0;
    double soundDevKhz = 0;       // peak deviation of the FM sound; 0: the system's own (50, in M and N 25)
    double soundLevelDb = 0;      // the sound carrier against the vision carrier's peak, dB (negative); 0: the system's own
    int pattern = 0;              // 0 card, 1 bars, 2 ramp
    // FM-ATV (amateur television on 23 cm and the microwave bands): the composite video frequency-modulates the carrier at the centre instead of
    // amplitude-modulating it (no vestigial sideband, constant envelope). fmDevMhz is the peak-to-peak deviation from sync tip to peak white;
    // 8 MHz fits a 16 MHz channel. Needs an output rate of 20 Msps or more.
    bool fmVideo = false;
    double fmDevMhz = 8;
    double fmSoundMhz = 0;        // FM-ATV: the FM sound subcarrier in the video (5.5, 6.0, 6.5 MHz ...); 0: none. `sound` and pullAudio are its programme
    double fmSoundDevKhz = 50;    // its peak deviation
    bool fmEmphasis = false;
    double nbtvDevKhz = 0;        // NBTV on FM: peak deviation, kHz (0: 5)
    NbtvSoundConfig nbtvSound;     // NBTV / any raster: the sound on a carrier of its own (atv_nbtv_sound.h); mod 0: none. rate is set by the synth
    double nbtvVideoDelaySec = 0; // NBTV / any raster: the live picture is sent this much later (the sound timing control, negative side)
    int nbtvFit = kNbtvFitCrop;   // NBTV / any raster: how a camera or file of another shape is put into the picture (NbtvFit)
    double nbtvOppKhz = -1;       // NBTV / any raster (system options 13, 14): the other sideband kept up to this, kHz (< 0 by modulation); `ident` is the text on the picture      // FM-ATV: video pre-emphasis (atv_emph.h)
    std::string ident;            // text on the test card; empty: ONAIR TEST
    // 48 kHz interleaved stereo for the sound carrier (mic / file). Empty: the built-in tone / melody of `sound`.
    std::function<int(float* stereo, int frames)> pullAudio;
    // Live camera / file: full-frame analog YUV at picW x picH (Y 0..1). Empty: the test card / bars of `pattern`.
    std::function<bool(double t, int w, int h, float* y, float* u, float* v)> pullVideo;   // t: the time in the signal of this field (s)
    // the picture format (atv_aspect.h): 0 Auto, 1 4:3, 2 16:9. The source (live picture or test card) is fitted into the frame without distortion and the WSS
    // of line 23 is sent to match (625 lines). pullAspect: the live source's width / height (empty or <= 0: 4:3, as the card). A source of the frame's own aspect is not changed.
    int aspect = 0;
    std::function<double()> pullAspect;
    bool groupDelay = true;
    bool nyquistTx = false;
    bool setup = true;            // 7.5 IRE black level in M
    int secamIdent = 0;           // SECAM: 0 lead-in on the lines and bottles in the field blanking, 1 lead-in only, 2 bottles only
    double level = 0.4;           // peak carrier amplitude (the complex samples then have an rms of about 0.2)
    double startSec = 0;          // time shown by the clock at the start
    uint64_t seed = 1;
    bool vbiTeletext = false;     // 625 lines: teletext page 100 in the blanking lines
    int vbiWss = -1;              // 625 lines: wide screen signalling on line 23, the 4 aspect bits b0..b3
    std::string vbiCaptions;      // 525 lines: line 21 captions, two characters a frame
    std::string vbiText;          // 625 lines: the text of the teletext pages from 100 on (empty: the test page), with vbiTeletext
    std::string vbiStation;       // the station's name in the data: teletext 8/30 and VPS (625 lines), extended data on line 284 (525)
    int vbiCni = 0;               // VPS: the 12-bit station code
    bool vbiVitc = false;         // time code on lines 19, 21 (625) or 14, 16 (525) of both fields
    int vbiCopy = -1;             // copy protection flags: 0 free, 1 no more, 2 once, 3 never; WSS bits (625 lines) or CGMS-A on line 20 (525); -1: not sent
    double clockUtc = 0;          // the clock in the data at the start, seconds since 1970
    double clockOffset = 0;       // local time minus UTC, seconds
    int vbiTestLine = 0;          // insertion test lines on this line of both fields (a white bar, 12 - 22 us) and the next (a multiburst 0.5 - 4 MHz); 0 none
};

class AtvCard;

class AtvGenerator {
public:
    explicit AtvGenerator(const AtvGenConfig& c);
    ~AtvGenerator();
    bool ok() const;
    const AtvFormat& format() const;
    const AtvGenConfig& config() const;
    void generate(cf32* out, size_t n);                 // the next n samples at config().rate
    void generate(size_t n, std::vector<cf32>& out);    // appends
    // The things that may change while it plays (noise, offsets, ghost, hum, compression, sound); false if something else differs
    bool update(const AtvGenConfig& c);
    // The composite video before modulation, at kInternalRate, as it is made (tests); the tap sees every sample once
    static constexpr double kInternalRate = 12e6;
    void setCompositeTap(std::function<void(const float*, size_t)> tap);
    // Whole lines of composite video, at least n samples, to the tap only: no carrier, filter or resampling (the FPV transmitter makes its
    // own FM carrier). Not to be mixed with generate() on the same generator.
    void renderComposite(size_t n);
    const AtvCard& card() const;
    // the instant (seconds) of the next output sample, and the frame that was being sent then
    double timeSec() const;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

std::unique_ptr<ModeSynth> makeAtvSynth(const SynthConfig& cfg, double sampleRate);   // nullptr: unsupported combination
std::unique_ptr<ModeSynth> makeAtvSynth(const SynthConfig& cfg, double sampleRate, const AtvGenConfig& extra);

} // namespace dect2
