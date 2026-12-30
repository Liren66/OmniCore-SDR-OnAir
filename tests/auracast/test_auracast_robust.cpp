// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Auracast receiver: results that do not depend on the caller's blocks, input rates with and without a period common to the channels, one receiver
// through retunes against a new one, offsets and drift of the carrier, steady carriers, broken samples, results cleared while a packet is on its way.
#include "dect2/auracast/auracast_gen.h"
#include "dect2/auracast/auracast_rx.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {
auracast::GenConfig mk(double rate, int phy) {
    auracast::GenConfig g;
    g.rate = rate; g.seconds = 0.4; g.snrDb = 30; g.cfoHz = 60e3;
    if (rate >= 14e6) { g.centerHz = 2440e6; g.advChannel = 17; g.syncChannel = 18; }
    auracast::BigInfo& i = g.big.info;
    g.big.on = true; g.big.sduLen = 60;
    i.numBis = 2; i.nse = 2; i.bn = 1; i.irc = 2; i.maxPdu = 60; i.isoIntervalUnits = 16; i.subInterval = 800; i.bisSpacing = 1600;
    i.seedAa = 0x78E52493; i.baseCrcInit = 0xA5C3; i.phy = phy; i.sduInterval = 20000; i.maxSdu = 60;
    i.chMap = rate >= 14e6 ? (1ull << 14 | 1ull << 15 | 1ull << 16 | 1ull << 19 | 1ull << 20) : (1ull << 10 | 1ull << 11);
    return g;
}
struct Got {
    int ann = 0, per = 0, wrong = 0; uint64_t pdus = 0; size_t sdus = 0; std::string all;   // all: every SDU and the times
    bool operator==(const Got& o) const { return ann == o.ann && per == o.per && pdus == o.pdus && all == o.all; }
};
Got feed(AuracastReceiver& rx, const std::vector<cf32>& cap, const auracast::GenConfig& g, const std::vector<size_t>& blocks) {
    for (size_t i = 0, k = 0; i < cap.size(); k++) { const size_t n = std::min(blocks[k % blocks.size()], cap.size() - i); rx.feed(cap.data() + i, n); i += n; }
    Got r;
    for (const auto& u : rx.takeSdus()) {
        if (u.data != auracast::testSdu(u.bis, u.index, g)) r.wrong++;
        r.sdus++; r.all += std::to_string(u.bis) + ":" + std::to_string(u.index) + "@" + std::to_string(u.timeSec) + std::string(u.data.begin(), u.data.end());
    }
    for (const auto& b : rx.broadcasts()) { r.ann += b.announcements; r.per += b.periodics; r.pdus += b.bisPdus; r.all += std::to_string(b.rssiDbfs) + "/" + std::to_string(b.lastSec); }
    return r;
}
Got fresh(const std::vector<cf32>& cap, const auracast::GenConfig& g, const std::vector<size_t>& blocks = {4096}, double offset = 0) {
    AuracastReceiver rx;
    rx.configure(g.rate, g.centerHz);
    if (offset != 0) rx.setSignalOffset(offset);
    return feed(rx, cap, g, blocks);
}
// 20 announcements and as many periodic packets, 20 BIG events of 2 SDUs (the first ones before the BIG is found)
bool full(const Got& r) { return r.ann >= 19 && r.per >= 19 && r.sdus >= 37 && r.wrong == 0; }
void add(std::vector<cf32>& x, double rate, double hz, float amp) { for (size_t i = 0; i < x.size(); i++) x[i] += std::polar(amp, (float)std::remainder(2 * dect2::math::kPi * hz / rate * (double)i, 2 * dect2::math::kPi)); }
#define SHOW(r) (r).ann, (r).per, (int)(r).sdus, (r).wrong
}

int main() {
    // the caller's blocks, with the channels off the mixer's zero
    for (int phy : {0, 1}) {
        const auto g = mk(8e6, phy); const auto cap = auracast::makeCapture(g);
        const Got ref = fresh(cap, g, {cap.size()}, 30e3);
        CHECK(full(ref), "phy %d: %d announcements %d periodic %d SDUs %d wrong", phy, SHOW(ref));
        for (const std::vector<size_t>& b : {std::vector<size_t>{1}, {7, 64, 501}, {512}, {4096}, {65536, 3}}) CHECK(fresh(cap, g, b, 30e3) == ref, "phy %d: blocks of %d... give something else", phy, (int)b[0]);
    }
    // rates: 2 MHz goes into 11 and (twice) into 12.5 Msps a whole number of times, into 8.192 not within the filter
    for (double rate : {8.192e6, 11e6, 12.5e6, 15.36e6, 20e6}) for (int phy : {0, 1}) {
        const auto g = mk(rate, phy); const Got r = fresh(auracast::makeCapture(g), g);
        CHECK(full(r), "%.3f Msps phy %d: %d announcements %d periodic %d SDUs %d wrong", rate / 1e6, phy, SHOW(r));
    }
    // one receiver through several captures of other rates and centres, then the same as a new one. The table and its addresses stay: cleared first.
    {
        AuracastReceiver rx;
        const auto g1 = mk(16e6, 1), g2 = mk(8e6, 0); auto g3 = mk(12.5e6, 1);
        g3.centerHz = 2425e6;
        const auto c1 = auracast::makeCapture(g1), c2 = auracast::makeCapture(g2), c3 = auracast::makeCapture(g3);
        AuracastTelemetry t; uint64_t seq = 0;
        for (int round = 0; round < 2; round++) {
            const auracast::GenConfig* gs[] = {&g1, &g2, &g3}; const std::vector<cf32>* cs[] = {&c1, &c2, &c3};
            for (int k = 0; k < 3; k++) {
                rx.configure(gs[k]->rate, gs[k]->centerHz); rx.clearResults();
                if (rx.telemetry(t, 0)) seq = t.seq;
                const Got r = feed(rx, *cs[k], *gs[k], {5000}), f = fresh(*cs[k], *gs[k], {5000});
                CHECK(full(f) && r == f, "round %d capture %d after a retune: %d announcements %d periodic %d SDUs %d wrong", round, k, SHOW(r));
                CHECK(rx.telemetry(t, seq) && t.timeSec > 0.35 && t.timeSec < 0.41, "no telemetry after the retune, or its clock is %.2f s", t.timeSec);
            }
        }
        // a short stay after a long one: its telemetry comes at once
        rx.configure(8e6, g2.centerHz); if (rx.telemetry(t, 0)) seq = t.seq;
        rx.feed(c2.data(), c2.size()); rx.telemetry(t, 0); seq = t.seq;
        rx.configure(8e6, g2.centerHz); rx.feed(c2.data(), 80000);
        CHECK(rx.telemetry(t, seq), "the telemetry waits for the time of the capture before");
    }
    // the carrier 100 and 150 kHz off, and drifting by 50 kHz within a packet: 120 packets each. The slicer that finds them must not lean on the noise before
    // a packet (103 to 108 of the 120 at 100 kHz, 70 to 79 at 150 kHz), nor the bits on the middle found at a packet's start (about 90 with drift at 15 dB).
    struct { double snr, cfo, drift; int least; } const offs[] = {{22, 0, 0, 119}, {22, 100e3, 0, 119}, {22, -100e3, 0, 119}, {22, 150e3, 0, 119}, {22, -150e3, 0, 119}, {15, 100e3, 50e3, 113}};
    for (const auto& o : offs) {
        int got = 0;
        for (uint32_t seed = 1; seed <= 3; seed++) {
            auracast::GenConfig g;
            g.seconds = 0.412; g.cfoHz = o.cfo; g.seed = seed; g.snrDb = 99;
            auto cap = auracast::makeCapture(g);
            double ph = 0;
            for (size_t i = 0; i < cap.size() && o.drift > 0; i++) {   // up and down, 1 ms each
                const double u = std::fmod((double)i / g.rate, 2e-3) / 1e-3;
                ph = std::remainder(ph + 2 * dect2::math::kPi * o.drift * ((u < 1 ? u : 2 - u) - 0.5) / g.rate, 2 * dect2::math::kPi);
                cap[i] *= std::polar(1.f, (float)ph);
            }
            genutil::NoiseSource ns(seed);
            ns.add(cap.data(), cap.size(), (float)std::sqrt(g.amp * g.amp / std::pow(10.0, o.snr / 10) * g.rate / 1e6 / 2));
            const Got r = fresh(cap, g);
            got += r.ann + r.per;
        }
        CHECK(got >= o.least, "%.0f dB, %.0f kHz off, %.0f kHz of drift: %d of 120 packets", o.snr, o.cfo / 1e3, o.drift / 1e3, got);
    }
    // steady carriers: at the centre (DC), under the announcements, and a strong one on another channel
    {
        const auto g = mk(16e6, 0); auto cap = auracast::makeCapture(g);
        add(cap, g.rate, 0, 0.05f); add(cap, g.rate, 2e6, 0.05f); add(cap, g.rate, -6e6, 1.f);
        const Got r = fresh(cap, g);
        CHECK(full(r), "with carriers: %d announcements %d periodic %d SDUs %d wrong", SHOW(r));
    }
    // broken samples: a run of them between packets, and single ones within the packets
    for (int phy : {0, 1}) {
        const auto g = mk(8e6, phy); auto cap = auracast::makeCapture(g);
        const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
        const float bad[] = {nan, inf, -inf, 1e9f, 3e38f};
        for (int k = 0; k < 400; k++) { cap[(size_t)(1000 + k)] = cf32(bad[k % 5], 0.f); cap[(size_t)(cap.size() / 4 + (size_t)k)] = cf32(0.1f, bad[k % 5]); }
        for (size_t k = 0; k < cap.size() / 2000; k++) cap[k * 2000 + 777] = cf32(bad[k % 5], bad[(k + 2) % 5]);   // and a single one every 0.25 ms: none of the packets may be lost by it
        const Got r = fresh(cap, g);
        CHECK(r.ann >= 19 && r.per >= 19 && r.sdus >= 36 && r.wrong == 0, "phy %d with broken samples: %d announcements %d periodic %d SDUs %d wrong", phy, SHOW(r));
    }
    // the results cleared between the end of a periodic packet's address and its decoding: the packet is dropped, and everything is heard again
    {
        const auto g = mk(8e6, 0); const auto cap = auracast::makeCapture(g);
        AuracastReceiver rx; rx.configure(g.rate, g.centerHz);
        const size_t at = (size_t)((0.002 + 0.1 + 0.006 + 0.0005) * g.rate);   // half a millisecond into the sixth periodic packet
        rx.feed(cap.data(), at); CHECK(!rx.broadcasts().empty(), "nothing heard before the results are cleared");
        rx.clearResults();
        rx.feed(cap.data() + at, 40000); CHECK(rx.broadcasts().empty(), "a cleared broadcast's packet was decoded");
        rx.feed(cap.data() + at + 40000, cap.size() - at - 40000);
        const auto v = rx.broadcasts(); CHECK(v.size() == 1 && v[0].periodics >= 13 && v[0].bigLocked, "not heard again after the results were cleared");
    }
    return testSummary("auracast_robust");
}
