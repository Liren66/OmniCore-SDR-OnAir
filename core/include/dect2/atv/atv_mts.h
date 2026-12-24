// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Stereo and second-language sound inside the one FM sound carrier of the 525-line systems:
//   BTSC (atv_btsc.h)  a pilot at the line rate fH, L-R on 2 fH (AM, no carrier, dbx-TV companded), a second programme (SAP) as FM on 5 fH;
//   EIAJ (Japan, ITU-R BS.707 annex)  L+R on the main channel (25 kHz), L-R or the second language as FM on 2 fH (+-10 kHz; the subcarrier deviates the
//        main carrier by 20 kHz in stereo, 15 kHz in two-language sound), and a control tone at 3.5 fH (2 kHz) which is amplitude modulated (60 %) with 982.5 Hz for stereo
//        or 922.5 Hz for two languages. Pre-emphasis 75 us in both channels, no companding.
// AtvMtsTx makes the deviation of the carrier for both; EiajRx decodes EIAJ from the deviation the BTSC receiver measures.
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace dect2 {

enum AtvMtsKind { kMtsBtscStereo = 1, kMtsBtscSap, kMtsEiajStereo, kMtsEiajDual };   // SAP: the main sound is the left channel, SAP the right one; Dual the same

class AtvMtsTx {
public:
    static constexpr double kRate = 768000;   // of the deviation samples: 16 a sample of 48 kHz sound
    using Pull = std::function<void(uint64_t i48, float& l, float& r)>;   // the sound, sample i48 of 48 kHz, -1 .. 1, without pre-emphasis; asked for in order
    AtvMtsTx(int kind, Pull pull);
    ~AtvMtsTx();
    float at(uint64_t i);   // the deviation (Hz) at sample i of kRate; i may go back by up to 1000 samples
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

struct EiajStatus {
    int mode = 0;               // 0 no control tone (mono), 1 stereo, 2 two languages
    double controlKhz = 0;      // the deviation of the control tone (2 kHz nominal)
};

class EiajRx {
public:
    EiajRx();
    ~EiajRx();
    void configure(double rate);   // of the deviation samples, 300 to 450 kHz
    void reset();
    // dev: the instantaneous deviation of the sound carrier (Hz). Appends 48 kHz sound while the control tone is there: left and right, or with two languages the first
    // (second = false) or the second language on both.
    void process(const float* dev, size_t n, bool second, std::vector<float>& l, std::vector<float>& r);
    EiajStatus status() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2
