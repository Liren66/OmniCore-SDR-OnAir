// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, any raster (atv_nbtv.h): the sound on a carrier of its own beside the picture, in wide FM or AM, as a second transmitter would
// send it. The receiver plays it with the picture (NbtvSoundRxOpts, atv_nbtv_sound_rx.h); any other one hears it in WFM or AM on its frequency.
// The sound can be moved against the picture
// (positive: later) so lips and sound meet at the receiver.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2 {

enum NbtvSoundMod { kNbtvSoundOff = 0, kNbtvSoundWfm = 1, kNbtvSoundAm = 2 };
enum NbtvSoundProg { kNbtvProgTone = 0, kNbtvProgMelody = 1, kNbtvProgCarrier = 2, kNbtvProgBeep = 3 };   // beep: the sync beep of the test card (atv_card.h)

struct NbtvSoundConfig {
    int mod = kNbtvSoundOff;
    double rate = 1e6;            // output sample rate (the picture's)
    double offsetHz = 0;          // the sound carrier from the picture carrier (the centre of the output); negative: below
    double audioBwHz = 5000;      // the programme is low-passed to this before it modulates
    double devHz = 25000;         // WFM: peak deviation at full scale
    double depth = 0.8;           // AM: modulation depth at full scale
    double preemphUs = 50;        // WFM: pre-emphasis (50 or 75 us, as the receiver's de-emphasis); 0: none
    double level = 0.13;          // the sound carrier's peak amplitude (the picture's is 0.4)
    double delaySec = 0;          // the sound goes out this much later than it comes in (0 .. 10 s)
    int prog = kNbtvProgTone;     // the programme when `pull` is empty: a tone with gaps, a melody, or the carrier alone
    double toneHz = 1000;
    std::function<int(float* stereo, int frames)> pull;   // 48 kHz interleaved stereo: the microphone or a file
};

// The width the sound carrier takes: AM twice the audio bandwidth, WFM twice the deviation plus twice the audio bandwidth (Carson)
double nbtvSoundWidthHz(const NbtvSoundConfig& c);
// Where the sender puts the sound by itself and the receiver looks for it: from the picture carrier, for a picture `pictureHz` wide on the air
// (nbtvWidthHz) in the modulation `pictureMod` (NbtvMod) and a sound carrier `soundHz` wide
double nbtvSoundAutoOffsetHz(double pictureHz, int pictureMod, double soundHz);

// The sound in the receiver
enum NbtvSoundRxMode { kNbtvSoundRxAuto = 0, kNbtvSoundRxOff = 1, kNbtvSoundRxWfm = 2, kNbtvSoundRxAm = 3 };
struct NbtvSoundRxOpts {
    int mode = kNbtvSoundRxAuto;  // NbtvSoundRxMode; automatic: looks for WFM, then AM, until one is there
    double offsetHz = 0;          // the sound carrier from the picture carrier; 0: where OnAir sends it
    double audioBwHz = 5000;
    double devHz = 25000;         // WFM: the deviation of full scale
};
// The sound timing control in ms (positive: sound later) as the delay of the sound and the delay of the picture; one of them is 0
double nbtvAudioDelaySec(double syncMs);
double nbtvVideoDelaySec(double syncMs);

class NbtvSoundGen {
public:
    explicit NbtvSoundGen(const NbtvSoundConfig& c);
    void add(cf32* out, size_t n);   // adds the sound carrier to the n samples
    const NbtvSoundConfig& config() const { return c_; }

private:
    struct Biquad { double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0; double run(double x); };
    void fill(size_t frames);        // appends programme samples at 48 kHz, filtered, to a48_
    double programme();              // the built-in programme, one 48 kHz sample
    NbtvSoundConfig c_;
    Biquad lp_[2];
    double pePrev_ = 0, peP_ = 0;    // WFM pre-emphasis
    std::vector<float> a48_;         // the filtered programme at 48 kHz, from sample base_
    size_t pos_ = 0;                 // a48_[pos_] is the sample at the read time
    double frac_ = 0, step_ = 0;     // the read time between pos_ and pos_ + 1; 48 kHz samples per output sample
    double ph_ = 0, carrierStep_ = 0;
    int64_t progN_ = 0;              // built-in programme samples made
    std::vector<float> pullBuf_;
};

} // namespace dect2
