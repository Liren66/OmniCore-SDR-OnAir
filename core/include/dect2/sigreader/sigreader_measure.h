// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the measuring part: what kind of keying a signal has, its symbol rate, shift, carrier error, width, strength and the
// timing of its bursts. The first look is the signal identifier's (engine/sig_ident.h, without its mode table's verdicts); what it names is
// then checked on the symbols themselves and the rate is measured again on its own spectral line. No bits, no mode names.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <string>

namespace dect2::sigreader {

enum class Family { Unknown, Fsk2, Fsk4, Ook, Bpsk, Qpsk, Psk8 };   // Fsk2 includes MSK and GMSK; Unknown includes every analog signal
const char* familyName(Family f);

struct Measurement {
    Family family = Family::Unknown;
    double confidence = 0;       // 0..1: how cleanly the symbols fall where the family says; 0 for Unknown
    double symbolRate = 0;       // symbols per second (0 when the family is Unknown)
    double shiftHz = 0;          // FSK: the distance between neighbouring levels
    double carrierHz = 0;        // the carrier's offset from the samples' centre
    double bandwidthHz = 0;      // the 99 % occupied bandwidth
    double snrDb = 0;
    int bursts = 0;              // bursts seen; 0 for a signal that is on all the time
    double burstStartSec = 0;    // the first whole burst, from the first sample
    double burstLengthSec = 0;   // its median length
    double burstPeriodSec = 0;   // median spacing of the burst starts (0: fewer than two, or irregular)
    std::string why;             // plain words: what decided it
};

// Up to a few seconds of complex samples around the signal; centreHz and widthHz are rough, from the samples' centre.
Measurement measureSignal(const cf32* x, size_t n, double rateHz, double centreHz, double widthHz);

}  // namespace dect2::sigreader
