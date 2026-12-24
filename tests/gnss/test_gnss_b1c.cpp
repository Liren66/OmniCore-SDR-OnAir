// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// BeiDou B1C (BDS SIS ICD B1C 1.0): the Weil codes, subframe 1, the CRC, the 64-ary LDPC codes through noise, subframes 2 and 3 built and read back,
// a whole B-CNAV1 frame through the interleaver; then a simulated sky on the L1 tune (1575.42 MHz) through the receiver: the satellites found,
// tracked and their B-CNAV1 ephemeris decoded with a radio frequency error and noise, from strong to weak, and next to GPS on the same band.
// Simulated data only.
#include "dect2/gnss/gnss_b1c.h"
#include "dect2/gnss/gnss_front.h"
#include "dect2/gnss/gnss_rx.h"
#include "dect2/gnss/gnss_tel.h"
#include "dect2/engine/test_parallel.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using dect2::testpar::CaseOut;
#define CHECK(c, ...) do { if (!(c)) out.fail(__LINE__, __VA_ARGS__); } while (0)

static B1cSf2 sampleSf2(int prn) {
    B1cSf2 s;
    s.wn = 1080; s.how = 37; s.iodc = 0x2A0 + prn; s.iode = s.iodc & 0xFF; s.satType = 3;
    s.toe = 36000 + 300 * 4; s.toc = s.toe;
    s.dA = -512.25 + 3.5 * prn; s.adot = 1.2e-4; s.dn0 = 1.1e-9; s.dn0dot = -2.0e-13;
    s.m0 = -2.1 + 0.07 * prn; s.e = 0.00061 + 1e-5 * prn; s.omega = -0.83; s.omega0 = 1.7 - 0.11 * prn; s.i0 = 0.9599;
    s.omegaDot = -6.8e-9; s.idot = 3.1e-10; s.cis = 2.2e-8; s.cic = -1.5e-8; s.crs = 41.25; s.crc = 188.5; s.cus = 7.8e-6; s.cuc = -2.4e-6;
    s.a0 = -3.1e-4 + 1e-6 * prn; s.a1 = 4.5e-12; s.a2 = 0;
    s.tgdB2ap = -3.2e-9; s.iscB1cd = 1.1e-9; s.tgdB1cp = 6.4e-9;
    return s;
}

static B1cSf3 sampleSf3() {
    B1cSf3 s;
    s.pageType = 1; s.health = 0; s.sismai = 3;
    s.utcValid = true; s.a0utc = 1.9e-9; s.a1utc = -2.2e-15; s.dtls = 4; s.wnot = 1079; s.wnlsf = 1079; s.dn = 3; s.dtlsf = 4; s.tot = 86400;
    return s;
}

static int unitChecks() {
    int fails = 0;
    auto fail = [&](const char* what) { printf("FAIL: %s\n", what); fails++; };
    // the codes: balanced to a few chips (truncated Weil codes), the data and pilot codes and the PRNs distinct, low cross-correlation at zero shift
    static uint8_t d[kB1cLen], p[kB1cLen], q[kB1cLen], s2[kB1cSecLen];
    for (int prn = 1; prn <= kB1cMaxPrn; prn++) {
        if (!b1cDataChips(prn, d) || !b1cPilotChips(prn, p) || !b1cPilotSecondary(prn, s2)) { fail("no code"); continue; }
        int od = 0, op = 0, os = 0, same = 0;
        for (int i = 0; i < kB1cLen; i++) { od += d[i]; op += p[i]; same += d[i] == p[i]; }
        for (int i = 0; i < kB1cSecLen; i++) os += s2[i];
        if (std::abs(2 * od - kB1cLen) > 120 || std::abs(2 * op - kB1cLen) > 120 || std::abs(2 * os - kB1cSecLen) > 60) fail("code not balanced");
        if (std::abs(2 * same - kB1cLen) > 400) fail("data and pilot codes correlate");
        b1cPilotChips(prn % kB1cMaxPrn + 1, q);
        int agree = 0;
        for (int i = 0; i < kB1cLen; i++) agree += p[i] == q[i];
        if (std::abs(2 * agree - kB1cLen) > 400) fail("pilot codes of two PRNs correlate");
    }
    if (b1cDataChips(0, d) || b1cPilotChips(64, p)) fail("a code outside 1..63");
    // subframe 1: the PRN is found in both polarities, a wrong PRN is not, the SOH is read back
    std::mt19937 rng(7);
    std::normal_distribution<float> nd(0.f, 1.f);
    uint8_t sf2[600], sf3[264], frame[kB1cFrameSyms];
    B1cSf2 a = sampleSf2(27);
    b1cBuildSf2(a, sf2);
    B1cSf3 c3 = sampleSf3();
    b1cBuildSf3Page1(c3, sf3);
    if (!b1cCrcOk(sf2, 600) || !b1cCrcOk(sf3, 264)) fail("CRC of a built subframe");
    sf2[100] ^= 1;
    if (b1cCrcOk(sf2, 600)) fail("CRC misses a flipped bit");
    sf2[100] ^= 1;
    b1cEncodeFrame(27, 123, sf2, sf3, frame);
    float soft[kB1cFrameSyms];
    for (int i = 0; i < kB1cFrameSyms; i++) soft[i] = frame[i] ? -1.f : 1.f;
    int soh = -1;
    if (b1cMatchSf1(soft, 27, 0, 0, &soh) != 1 || soh != 123) fail("subframe 1, normal polarity");
    float inv[72];
    for (int i = 0; i < 72; i++) inv[i] = -soft[i];
    if (b1cMatchSf1(inv, 27, 0, 0, &soh) != -1 || soh != 123) fail("subframe 1, inverted polarity");
    if (b1cMatchSf1(soft, 28, 4, 10, &soh) != 0) fail("subframe 1 matched a wrong PRN");
    // subframes 2 and 3 back from the bits: building the parsed fields again gives the same bits, and the fields are within their scale
    B1cSf2 b;
    b1cParseSf2(sf2, b);
    uint8_t again[600];
    b1cBuildSf2(b, again);
    if (memcmp(again, sf2, 600)) fail("subframe 2 round trip");
    if (b.wn != a.wn || b.how != a.how || b.iodc != a.iodc || b.iode != a.iode || b.satType != a.satType || b.toe != a.toe || b.toc != a.toc) fail("subframe 2 integers");
    if (std::fabs(b.dA - a.dA) > 0.002 || std::fabs(b.m0 - a.m0) > 1e-9 || std::fabs(b.e - a.e) > 1e-10 || std::fabs(b.omega0 - a.omega0) > 1e-9 ||
        std::fabs(b.crs - a.crs) > 0.004 || std::fabs(b.a0 - a.a0) > 1e-10 || std::fabs(b.tgdB1cp - a.tgdB1cp) > 1e-10 || std::fabs(b.adot - a.adot) > 1e-6)
        fail("subframe 2 fields");
    B1cSf3 c;
    b1cParseSf3(sf3, c);
    if (c.pageType != 1 || c.health != 0 || c.sismai != 3 || c.dtls != 4 || c.wnot != 1079 || c.dn != 3 || std::fabs(c.a0utc - c3.a0utc) > 1e-10)
        fail("subframe 3 page type 1");
    // the frame through the deinterleaver and both LDPC decoders, noiseless
    float llr[kB1cFrameSyms];
    for (int i = 0; i < kB1cFrameSyms; i++) llr[i] = 8.f * soft[i];
    B1cFrame f;
    b1cDecodeFrame(llr, f);
    if (!f.sf2Ok || !f.sf3Ok || memcmp(f.sf2, sf2, 600) || memcmp(f.sf3, sf3, 264) || f.corrected != 0) fail("frame round trip");
    // the LDPC code of subframe 2 through noise: the frames decoded of 30 at a symbol SNR (Es/N0) of +1, 0, -1 and -2 dB
    uint8_t code[1200], info[600];
    b1cLdpcEncode(2, sf2, code);
    for (int i = 0; i < 600; i++) if (code[i] != sf2[i]) { fail("LDPC code not systematic"); break; }
    const double esn0[4] = {1, 0, -1, -2};
    int good[4] = {};
    float y[1200];
    for (int k = 0; k < 4; k++) {
        const float sigma = (float)std::sqrt(0.5 * std::pow(10.0, -esn0[k] / 10.0));   // Es/N0 = 1 / (2 sigma^2)
        for (int t = 0; t < 30; t++) {
            for (int i = 0; i < 1200; i++) y[i] = 2.f * ((code[i] ? -1.f : 1.f) + sigma * nd(rng)) / (sigma * sigma);
            good[k] += b1cLdpcDecode(2, y, info) >= 0 && !memcmp(info, sf2, 600);
        }
    }
    printf("LDPC(200,100) subframe 2 decoded of 30: Es/N0 +1 dB %d, 0 dB %d, -1 dB %d, -2 dB %d\n", good[0], good[1], good[2], good[3]);
    if (good[0] < 29 || good[1] < 27) fail("LDPC decoding through noise");
    // the B1C front end skips its input while nothing uses it: the samples made after a skip are the ones it would have made without it
    // (the same numbering and carrier phase), once the excision overlap (one hop of 1024) has filled again
    {
        std::vector<cf32> x(400000);
        std::mt19937 rg(7);
        std::normal_distribution<float> nz(0.f, 1.f);
        for (size_t i = 0; i < x.size(); i++) x[i] = cf32(nz(rg), nz(rg));
        GnssBand a, b;
        a.init(4e6, 12345.0, 3.2768e6, 1 << 20);
        b.init(4e6, 12345.0, 3.2768e6, 1 << 20);
        a.setExcision(false); b.setExcision(false);   // an excised bin depends on where the frames fall, which a skip moves
        a.process(x.data(), 150000); a.process(x.data() + 150000, 250000);
        b.process(x.data(), 50000); b.skip(100000); b.process(x.data() + 150000, 250000);
        const int64_t from = b.base() + 1024, to = std::min(a.end(), b.end());
        double worst = 0;
        // the output resumes at the first sample whose filter lies after the skip (150000 input samples = 122880 outputs at 3.2768 / 4)
        if (std::llabs(a.end() - b.end()) >= 1024 || b.base() < 122880 || b.base() > 122880 + 16 || to - from < 100000) fail("band skip: output numbering");
        else for (int64_t i = from; i < to; i++) worst = std::max(worst, (double)std::abs(*a.at(i) - *b.at(i)));
        printf("band skip: resumes at %lld, %lld samples compared, largest difference %.2g\n", (long long)b.base(), (long long)(to - from), worst);
        if (worst > 1e-3) fail("band skip: samples after the skip differ");
    }
    return fails;
}

struct SatCase { int prn; double cn0, dopplerHz; int startEpoch; };
struct Case {
    const char* name;
    double rate, offsetHz, secs;
    bool gpsToo;
    std::vector<SatCase> sats;
    double mustCn0;   // every satellite at or above this C/N0 must give its ephemeris
};

static void runCase(const Case& k, CaseOut& out) {
    std::vector<B1cSimSat> sats;
    std::vector<GpsEphemeris> sent;
    for (const SatCase& sc : k.sats) {
        B1cSimSat s;
        s.prn = sc.prn; s.cn0 = sc.cn0; s.dopplerHz = sc.dopplerHz;
        // the code leads by startEpoch whole periods and a fraction: the stream starts that far into the first frame
        s.delayChips = -(sc.startEpoch * (double)kB1cLen + 3071.37 + 517.0 * sc.prn);
        s.phase0 = 0.3 * sc.prn;
        const B1cSf2 a = sampleSf2(sc.prn);
        uint8_t sf2[600], sf3[264], frame[kB1cFrameSyms];
        b1cBuildSf2(a, sf2);
        b1cBuildSf3Page1(sampleSf3(), sf3);
        B1cSf2 q;
        b1cParseSf2(sf2, q);   // what the receiver can get: the fields rounded to their scale
        GpsEphemeris e;
        b1cEphemeris(q, sc.prn, e);
        sent.push_back(e);
        for (int fr = 0; fr < 8; fr++) {
            b1cEncodeFrame(sc.prn, 40 + fr, sf2, sf3, frame);
            s.symbols.insert(s.symbols.end(), frame, frame + kB1cFrameSyms);
        }
        sats.push_back(s);
    }
    B1cSim sim;
    sim.init(k.rate, k.offsetHz, sats, 1234u + (uint32_t)k.sats.size());
    GnssReceiver rx;
    rx.configure(k.rate);
    rx.setCenterMhz(1575.42);
    rx.setWeekReference(2400);
    if (!k.gpsToo) rx.setSystems(gnssSystemBit(GnssBeidou));
    // a narrow window and a light search keep the run short (the satellites lie within +-1.5 kHz of the window centre)
    rx.setSearchRange(1500);
    rx.setAcquisitionRate(6);
    std::vector<std::string> log;
    rx.setLogCallback([&](const std::string& s) { log.push_back(s); });
    const size_t chunk = (size_t)(k.rate * 0.025), total = (size_t)(k.secs * k.rate);
    std::vector<cf32> buf(chunk);
    GnssTelemetry t;
    uint64_t seq = 0;
    std::vector<double> firstLock(k.sats.size(), -1), firstEph(k.sats.size(), -1);
    double cpu = 0;                 // the receiver's CPU time (feed() only)
    for (size_t done = 0; done < total; done += chunk) {
        sim.generate(buf.data(), chunk);
        const double c0 = threadCpuSecs();
        rx.feed(buf.data(), chunk);
        cpu += threadCpuSecs() - c0;
        GnssTelemetry n;
        if (!rx.telemetry(n, seq)) continue;
        seq = n.seq; t = n;
        bool all = true;
        for (size_t i = 0; i < k.sats.size(); i++) {
            for (auto& ch : t.channels) if (ch.sys == GnssBeidou && ch.prn == k.sats[i].prn && ch.state >= GnssChLocked && firstLock[i] < 0) firstLock[i] = t.signalSecs;
            for (auto& nv : t.nav) if (nv.sys == GnssBeidou && nv.prn == k.sats[i].prn && nv.hasEphemeris && firstEph[i] < 0) firstEph[i] = t.signalSecs;
            all = all && firstEph[i] >= 0;
        }
        if (all) break;
    }
    CHECK((t.decodeMask & gnssSystemBit(GnssBeidou)) != 0, "BeiDou B1C is not decoded on 1575.42 MHz");
    if (k.gpsToo) CHECK(t.activeMask == gnssSystemBit(GnssGps), "next to GPS the L1 band is GPS's (active mask %u)", t.activeMask);
    else CHECK((t.activeMask & gnssSystemBit(GnssBeidou)) != 0, "the B1C band is not active on its own");
    out.print("%s: %.0f s of signal, %.1f Msps, radio error %+.0f Hz, receiver CPU %.1f s (%.3f x real time)\n", k.name, t.signalSecs, k.rate / 1e6, k.offsetHz,
              cpu, cpu / std::max(t.signalSecs, 1e-9));
    double lowest = 1e9;
    for (size_t i = 0; i < k.sats.size(); i++) {
        const SatCase& sc = k.sats[i];
        const GnssChannel* ch = nullptr;
        for (auto& c : t.channels) if (c.sys == GnssBeidou && c.prn == sc.prn) ch = &c;
        GpsEphemeris e;
        int week = 0;
        const bool has = rx.getEphemerisOf(GnssBeidou, sc.prn, e, &week);
        const GpsEphemeris& b = sent[i];
        const bool same = has && e.sqrtA == b.sqrtA && e.e == b.e && e.m0 == b.m0 && e.omega0 == b.omega0 && e.i0 == b.i0 && e.omega == b.omega &&
                          e.omegaDot == b.omegaDot && e.idot == b.idot && e.dn == b.dn && e.cuc == b.cuc && e.cus == b.cus && e.crc == b.crc && e.crs == b.crs &&
                          e.cic == b.cic && e.cis == b.cis && e.toe == b.toe && e.toc == b.toc && e.af0 == b.af0 && e.af1 == b.af1 && e.af2 == b.af2 &&
                          e.tgd == b.tgd && e.iodc == b.iodc && e.adot == b.adot && e.dnDot == b.dnDot && e.beidou && !e.geo && e.health == 0 && week == 1080;
        out.print("  C%02d sent at %.0f dB-Hz, Doppler %+5.0f Hz: %s, C/N0 %.1f, frames %u good %u bad, lock %.0f s (%.0f s held), ephemeris %.0f s%s\n", sc.prn,
                  sc.cn0, sc.dopplerHz, ch ? gnssChStateName(ch->state) : "not tracked", ch ? ch->cn0 : 0.f, ch ? ch->framesOk : 0u, ch ? ch->framesBad : 0u,
                  firstLock[i], ch ? ch->lockSecs : 0.f, firstEph[i], has ? (same ? ", same as sent" : ", DIFFERS from what was sent") : "");
        char nm[8];
        snprintf(nm, sizeof nm, "C%02d", sc.prn);
        for (auto& s : log) if (s.find(nm) != std::string::npos) out.print("    log: %s\n", s.c_str());
        if (has) CHECK(same, "C%02d: the decoded ephemeris differs from the one sent", sc.prn);
        if (sc.cn0 >= k.mustCn0) CHECK(has, "C%02d at %.0f dB-Hz: no ephemeris", sc.prn, sc.cn0);
        if (same) lowest = std::min(lowest, sc.cn0);
    }
    if (lowest < 1e9) out.print("  lowest C/N0 decoded: %.0f dB-Hz\n", lowest);
}

int main() {
    const int uf = unitChecks();
    if (uf) { printf("%d unit failure(s)\n", uf); return 1; }
    const Case cases[] = {
        // a frame starts every 1800 symbols (18 s): startEpoch puts the first whole frame 1800 - startEpoch symbols into the stream; the run ends once
        // every satellite has its ephemeris
        {"B1C alone, strong to weak", 4e6, 800.0, 46, false, {{19, 45, -400, 1100}, {20, 38, 400, 1000}, {21, 34, 100, 1050}, {22, 31, -300, 1700}}, 31},
        // next to GPS the search is light: this satellite is found after about 9 s, so its frame starts at 13 s (it started at 5 s, before the lock, and the next one ended after the run)
        {"B1C next to GPS L1", 4e6, -700.0, 34, true, {{19, 42, 350, 500}}, 42},
    };
    if (getenv("GNSS_CASE")) { CaseOut out; runCase(cases[atoi(getenv("GNSS_CASE"))], out); fputs(out.text.c_str(), stdout); return out.fails ? 1 : 0; }
    const int fails = dect2::testpar::runCases(2, [&](size_t i, CaseOut& out) { runCase(cases[i], out); }, {0, 1});
    if (fails) { printf("%d failure(s)\n", fails); return 1; }
    printf("gnss b1c: ok\n");
    return 0;
}
