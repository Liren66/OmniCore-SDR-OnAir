// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The radio for a mode: verdicts, the automatic choice and the single-capture plan.
#include "dect2/station/station.h"
#include <cmath>
#include <cstdio>
using namespace dect2::station;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static Radio radio(const char* id, double lo, double hi, double rate) { Radio r; r.id = id; r.name = id; r.minHz = lo; r.maxHz = hi; r.maxRateHz = rate; return r; }
static ModeNeed need(double hz, double rate) { ModeNeed n; n.freqHz = hz; n.minRateHz = rate; return n; }
static bool has(const Verdict& v, Missing m) { for (Missing x : v.missing) if (x == m) return true; return false; }
static std::vector<Radio> two() { return {radio("rtl", 24e6, 1766e6, 3.2e6), radio("hackrf", 1e6, 6000e6, 20e6)}; }

static void testVerdicts() {
    { Verdict v = assess({}, need(100e6, 2e6)); CHECK(!v.ok); CHECK(v.radio == -1); CHECK(v.missing.empty()); }   // no radios: no claim
    const std::vector<Radio> s = two();
    Verdict v = assess(s, need(100e6, 2e6)); CHECK(v.ok); CHECK(v.radio == 0);   // the narrow radio is enough, the wide one stays free
    v = assess(s, need(100e6, 8e6)); CHECK(v.ok); CHECK(v.radio == 1);           // only the wide radio has the rate
    v = assess(s, need(5800e6, 2e6)); CHECK(v.ok); CHECK(v.radio == 1);          // only the wide radio tunes it
    v = assess(s, need(10000e6, 2e6)); CHECK(!v.ok); CHECK(has(v, Missing::RadioRange)); CHECK(!has(v, Missing::RadioRate));
    v = assess(s, need(100e6, 40e6)); CHECK(!v.ok); CHECK(has(v, Missing::RadioRate)); CHECK(!has(v, Missing::RadioRange));
    CHECK(assess(s, need(0, 0)).ok);                                             // an unknown frequency or rate makes no claim about either
    CHECK(assess({radio("x", 0, 0, 0)}, need(100e6, 2e6)).ok);                   // neither does a radio that does not say
}

static void testBusy() {
    const std::vector<Radio> s = two();
    Verdict v = assess(s, need(100e6, 2e6), {true, false}); CHECK(v.ok); CHECK(v.radio == 1);
    v = assess(s, need(100e6, 2e6), {true, true}); CHECK(!v.ok); CHECK(v.radio == -1); CHECK(has(v, Missing::NoRadioFree));
}

static void testNeverPickSetupSource() {   // #798: an IQ stream (range unbounded) must never win the automatic choice
    std::vector<Radio> s = {radio("rsp", 1e3, 2000e6, 10e6), radio("iqstream", 0, 281e12, 100e6)};
    s[1].autoPick = false;
    CHECK(pickRadio(s, need(5800e6, 2e6), 0) == 0);   // nobody else reaches it: stays on the RSP
    CHECK(assess(s, need(5800e6, 2e6)).radio != 1);
    s[1].autoPick = true;
    CHECK(pickRadio(s, need(5800e6, 2e6), 0) == 1);   // without the flag it would have been taken
}

static void testPick() {
    const std::vector<Radio> s = two();
    // the current one does the job: never moved, even with a "better" one around
    CHECK(pickRadio(s, need(100e6, 2e6), 1) == 1);
    CHECK(pickRadio(s, need(100e6, 2e6), 0) == 0);
    // the current one cannot: moved
    CHECK(pickRadio(s, need(100e6, 8e6), 0) == 1);
    CHECK(pickRadio(s, need(5800e6, 2e6), 0) == 1);
    // the current one is busy: moved
    CHECK(pickRadio(s, need(100e6, 2e6), 0, {true, false}) == 1);
    // nobody can do it: stays
    CHECK(pickRadio(s, need(10000e6, 2e6), 0) == 0);
    // not a radio (test signal, file)
    CHECK(pickRadio(s, need(100e6, 2e6), -1) == -1);
    // the only other is busy: stays
    CHECK(pickRadio(s, need(100e6, 8e6), 0, {false, true}) == 0);
}

static void testPlan() {
    // two channels inside 2 Msps
    CapturePlan p = planCapture({{144.8e6, 25e3}, {145.5e6, 25e3}}, 20e6);
    CHECK(p.fits); CHECK(p.outside.empty());
    CHECK(p.centerHz - p.rateHz * 0.4 <= 144.8e6 - 12.5e3); CHECK(p.centerHz + p.rateHz * 0.4 >= 145.5e6 + 12.5e3);
    CHECK(p.rateHz < 2e6);
    // minimum rate respected
    p = planCapture({{144.8e6, 25e3}}, 20e6, 2e6); CHECK(p.fits); CHECK(p.rateHz == 2e6);
    // too far apart for the radio: the bigger group wins
    p = planCapture({{100e6, 200e3}, {162e6, 25e3}, {161.975e6, 25e3}}, 3.2e6);
    CHECK(!p.fits); CHECK(p.outside.size() == 1); CHECK(p.outside[0] == 0);
    // a tie goes to the earlier channel of the list
    p = planCapture({{162e6, 25e3}, {100e6, 25e3}}, 3.2e6);
    CHECK(!p.fits); CHECK(p.outside.size() == 1); CHECK(p.outside[0] == 1);
    // one channel wider than the radio
    p = planCapture({{600e6, 8e6}}, 3.2e6); CHECK(!p.fits); CHECK(p.outside.size() == 1); CHECK(p.rateHz == 0);
    // no limit
    p = planCapture({{100e6, 1e6}, {900e6, 1e6}}, 0); CHECK(p.fits); CHECK(p.rateHz > 800e6);
    // nothing
    CHECK(!planCapture({}, 20e6).fits);
    // the centre stays off a channel when there is room: a channel in the middle of three
    p = planCapture({{100e6, 25e3}, {100.5e6, 25e3}, {101e6, 25e3}}, 20e6, 4e6);
    CHECK(p.fits);
    CHECK(!(p.centerHz >= 100.5e6 - 12.5e3 && p.centerHz <= 100.5e6 + 12.5e3));
    CHECK(p.centerHz - p.rateHz * 0.4 <= 100e6 - 12.5e3); CHECK(p.centerHz + p.rateHz * 0.4 >= 101e6 + 12.5e3);
    // exactly filling the usable part
    p = planCapture({{100e6, 8e6}}, 10e6); CHECK(p.fits); CHECK(std::fabs(p.rateHz - 10e6) < 1);
    // every order of three channels gives the same window
    double f[3] = {430e6, 433.9e6, 435e6};
    int perm[6][3] = {{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    for (auto& q : perm) {
        p = planCapture({{f[q[0]], 25e3}, {f[q[1]], 25e3}, {f[q[2]], 25e3}}, 20e6);
        CHECK(p.fits); CHECK(p.centerHz - p.rateHz * 0.4 <= 430e6 - 12.5e3); CHECK(p.centerHz + p.rateHz * 0.4 >= 435e6 + 12.5e3);
    }
}

int main() {
    testVerdicts(); testBusy(); testPick(); testNeverPickSetupSource(); testPlan();
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("station ok\n");
    return 0;
}
