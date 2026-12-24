// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, any raster: receives the sound carrier beside the picture (sent by atv_nbtv_sound.h, or by a second transmitter), wide FM or AM.
#pragma once
#include "atv_cdec.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_nbtv_sound.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/exact_resampler.h"
#include <complex>
#include <vector>

namespace dect2 {

class NbtvSoundRx {
public:
    // fs: the input rate. pictureHz: the width of the picture on the air, mod: its modulation (NbtvMod): they give the automatic offset
    void configure(double fs, const NbtvSoundRxOpts& o, double pictureHz, int pictureMod);
    void reset();
    // where the picture carrier is now, from the centre of the input: the sound keeps its distance from it
    void setPictureCarrier(double hz) { carrier_ = hz; }
    // n samples of the input; appends sound at 48 kHz (silence while there is no carrier). False: switched off, or outside the input
    bool process(const cf32* x, size_t n, std::vector<float>& out);
    bool on() const { return on_; }
    bool fits() const { return fits_; }           // the input is wide enough for it
    bool present() const { return present_; }
    int mod() const { return mod_; }              // NbtvSoundMod in use (found, with Automatic)
    double offsetHz() const { return off_ + trim_; }   // from the picture carrier
    float devKhz() const { return devKhz_; }
    float levelDb() const { return levelDb_; }

private:
    void setup(int mod);
    void look(const cf32* x, size_t n);   // while there is no sound: where else above the picture a carrier stands
    void next();                          // the next kind and place to try
    NbtvSoundRxOpts o_;
    std::vector<double> places_;          // the carriers look() found, the strongest first (from the picture carrier)
    int place_ = -1;                      // -1: where OnAir sends it
    std::vector<float> fr_, fi_;
    std::vector<double> spec_;
    int nSpec_ = 0;
    size_t skip_ = 0;
    double fs_ = 0, picHz_ = 0, carrier_ = 0, off_ = 0, trim_ = 0, ph_ = 0, fs2_ = 0;
    int picMod_ = 0, mod_ = kNbtvSoundOff;
    bool on_ = false, fits_ = false, present_ = false;
    atvdsp::CDec s1_, s2_, sc_, sa_;
    ExactResampler rs_;
    std::vector<float> mi_, mq_, ai_, aq_, bi_, bq_, gi_, gq_, d_, zero_, ci_, cq_;
    std::vector<cf32> ri_, ro_;
    cf32 prev_ = cf32(1, 0);
    double de_ = 0, deK_ = 1, env_ = 0, gain_ = 0;
    double sumA_ = 0, sumAA_ = 0, sumF_ = 0, sumFF_ = 0, maxF_ = 0, sumS_ = 0;
    size_t nStat_ = 0, nS_ = 0;
    int bad_ = 0, good_ = 0;
    float devKhz_ = 0, levelDb_ = -120;
};

} // namespace dect2
