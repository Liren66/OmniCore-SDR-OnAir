// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// BeiDou B1C on 1575.42 MHz (BDS SIS ICD, Open Service Signal B1C, version 1.0, CSNO 2017).
//
// Signal (ICD 4): a data component (1/4 of the power, BOC(1,1)) and a pilot component in quadrature (3/4 of the power, QMBOC(6,1,4/33): BOC(1,1) with
// 29/33 of it, BOC(6,1) with 4/33). Both primary codes are 10230 chips at 1.023 Mcps (10 ms); the pilot also has a secondary code of 1800 chips, one
// chip per primary period (18 s). The codes are truncated Weil codes (ICD 5.2): a Legendre sequence L of length 10243 (3607 for the secondary code),
// W(k; w) = L(k) xor L((k + w) mod N), and chip n of the code is W((n + p - 1) mod N; w), where w (phase difference) and p (truncation point) are given
// per PRN in ICD Tables 5-2 .. 5-4.
//
// B-CNAV1 (ICD 6): one frame of 1800 symbols every 18 s, one symbol per 10 ms data code period. Subframe 1 (72 symbols): the PRN in BCH(21,6) and the
// seconds of hour (SOH, in units of 18 s) in BCH(51,8). Subframe 2 (600 bits with a CRC-24Q) in a 64-ary LDPC(200,100) code, subframe 3 (264 bits with
// a CRC-24Q) in a 64-ary LDPC(88,44) code; the two are block interleaved (36 rows x 48 columns, ICD 6.2.3). The LDPC parity check matrices of
// ICD 6.2.2 are in gnss_b1c_tables.inc.
//
// The receiver tracks the BOC(1,1) part of the pilot (a Costas loop rides over the secondary code) and reads the data symbols from a second prompt
// correlator with the data code, 90 degrees from the pilot. The frame is found by its subframe 1 (the PRN code is known) and the polarity with it.
#pragma once
#include "gnss_nav.h"
#include "dect2/common/ring.h"
#include <cstdint>
#include <random>
#include <vector>

namespace dect2 {

constexpr int kB1cLen = 10230;
constexpr double kB1cChipRate = 1.023e6;
constexpr int kB1cSecLen = 1800;
constexpr int kB1cMaxPrn = 63;
constexpr int kB1cFrameSyms = 1800;
constexpr double kB1cArefMeo = 27906100.0, kB1cArefIgso = 42162200.0;   // ICD Table 6-6: the reference semi-major axes (MEO; IGSO and GEO)

// The codes as 0/1 (logic 0 is +1 on the carrier); false for a PRN outside 1..63
bool b1cDataChips(int prn, uint8_t* chips);        // 10230 chips
bool b1cPilotChips(int prn, uint8_t* chips);       // 10230 chips
bool b1cPilotSecondary(int prn, uint8_t* chips);   // 1800 chips
// The satellites that send B1C: the BDS-3 MEO and IGSO satellites (ranging codes 19 .. 58); the GEO ones (59 .. 63) do not
inline bool b1cSends(int prn) { return prn >= 19 && prn <= 58; }

// ------------------------------------------------------------------ B-CNAV1 coding
// Subframe 1: the 21 symbols of the PRN and the 51 of the SOH (0..199), as 0/1 in the order sent
void b1cSf1Prn(int prn, uint8_t* out21);
void b1cSf1Soh(int soh, uint8_t* out51);
// CRC-24Q of the first n - 24 bits written into the last 24 (n = 600 for subframe 2, 264 for subframe 3); b1cCrcOk checks it
void b1cSetCrc(uint8_t* bits, int n);
bool b1cCrcOk(const uint8_t* bits, int n);
// The 64-ary LDPC codes: which = 2 (subframe 2: 600 information bits, 1200 code bits) or 3 (subframe 3: 264 and 528). The code is systematic: the
// information bits first. Decoding takes the log-likelihood ratios of the code bits (positive: bit 0 more likely) and returns the information bits;
// the number of code bits it changed, or -1 when it found no codeword.
bool b1cLdpcEncode(int which, const uint8_t* info, uint8_t* code);
int b1cLdpcDecode(int which, const float* llr, uint8_t* info);
// A whole frame: subframe 2 (600 bits, CRC included) and subframe 3 (264 bits, CRC included) into the 1800 symbols as sent (0/1)
void b1cEncodeFrame(int prn, int soh, const uint8_t* sf2, const uint8_t* sf3, uint8_t* out1800);
// The interleaver of subframes 2 and 3 (ICD 6.2.3): 1728 symbols as sent after subframe 1 into the 1200 of subframe 2 and the 528 of subframe 3
void b1cDeinterleave(const float* in1728, float* sf2, float* sf3);

struct B1cFrame {
    int prn = 0, soh = -1;
    bool sf2Ok = false, sf3Ok = false;
    int corrected = 0;             // code bits the LDPC decoders changed
    uint8_t sf2[600] = {}, sf3[264] = {};
};
// Subframe 1 of 72 soft symbols (positive: bit 0) against this PRN: the polarity (+1, -1) when the PRN code matches with at most maxErr symbol errors,
// 0 otherwise. *soh: the SOH whose code is nearest (-1 when more than maxSohErr symbols differ).
int b1cMatchSf1(const float* soft72, int prn, int maxErr, int maxSohErr, int* soh);
// Subframes 2 and 3 of a frame from its 1800 soft symbols (positive: bit 0 after the polarity is taken out), scaled as log-likelihood ratios
void b1cDecodeFrame(const float* llr1800, B1cFrame& f);

// ------------------------------------------------------------------ the message
// Subframe 2 (ICD 6.2.3, Figure 6-8): the week, the hours of week, IODC and IODE, the ephemeris, the clock and the group delays
struct B1cSf2 {
    int wn = 0, how = 0, iodc = 0, iode = 0;
    int satType = 3;               // 1 GEO, 2 IGSO, 3 MEO
    double toe = 0, toc = 0;
    double dA = 0, adot = 0, dn0 = 0, dn0dot = 0, m0 = 0, e = 0, omega = 0;
    double omega0 = 0, i0 = 0, omegaDot = 0, idot = 0, cis = 0, cic = 0, crs = 0, crc = 0, cus = 0, cuc = 0;
    double a0 = 0, a1 = 0, a2 = 0;
    double tgdB2ap = 0, iscB1cd = 0, tgdB1cp = 0;
};
void b1cParseSf2(const uint8_t* sf2, B1cSf2& s);
// The bits of subframe 2 (the fields rounded to their scale) and its CRC
void b1cBuildSf2(const B1cSf2& s, uint8_t* sf2);
// The ephemeris in the receiver's form: BeiDou constants, BDT, tgd = TGD_B1Cp (the pilot is tracked)
void b1cEphemeris(const B1cSf2& s, int prn, GpsEphemeris& e);
// Subframe 3 (ICD 6.2.4): the page type (1..4) and, on page type 1, the health, the integrity flags and the BDT - UTC parameters
struct B1cSf3 {
    int pageType = 0;
    int health = -1;               // HS: 0 healthy
    int dif = 0, sif = 0, aif = 0, sismai = 0;
    bool utcValid = false;
    double a0utc = 0, a1utc = 0;
    int dtls = 0, wnot = 0, wnlsf = 0, dn = 0, dtlsf = 0;
    double tot = 0;
};
void b1cParseSf3(const uint8_t* sf3, B1cSf3& s);
void b1cBuildSf3Page1(const B1cSf3& s, uint8_t* sf3);

// ------------------------------------------------------------------ a test signal
// The B1C signal of a few satellites with noise, for the tests: complex baseband at `fs`, the carrier at `offsetHz` (radio error plus where 1575.42 MHz
// lies from the tuned centre). Every satellite: Doppler, its code delay at sample 0 and a C/N0 (of the whole signal; the receiver sees the BOC(1,1)
// parts only: 1/4 data, 3/4 x 29/33 pilot), and its symbols (whole frames back to back, repeated).
struct B1cSimSat {
    int prn = 0;
    double dopplerHz = 0;
    double delayChips = 0;         // the code phase lags by this many chips at sample 0 (negative: it leads, the stream starts inside the symbols)
    double cn0 = 45;
    std::vector<uint8_t> symbols;  // the frames back to back as sent (0/1), from the first symbol of the first frame
    double phase0 = 0;
};
class B1cSim {
public:
    void init(double fs, double offsetHz, const std::vector<B1cSimSat>& sats, uint32_t seed);
    // the next n samples (unit noise power per component)
    void generate(cf32* out, size_t n);
private:
    double fs_ = 0, off_ = 0;
    std::vector<B1cSimSat> sats_;
    std::vector<std::vector<int8_t>> pilot_, data_, sec_;
    int64_t n0_ = 0;
    std::mt19937 rng_;
    std::normal_distribution<float> nd_{0.f, 1.f};
};

} // namespace dect2
