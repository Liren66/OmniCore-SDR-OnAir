// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The first-run setup's tables and rules (app/ui/learn_logic.h): antennas, regions, radio notes, resuming, and the antenna tips.
#include "../../app/ui/learn_logic.h"
#include <cstdio>
#include <cstring>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)


int main() {
    using namespace learn;
    // the tables
    for (int i = 0; i < AntCount; i++) CHECK(antennas()[i].label && *antennas()[i].blurb, "antenna %d is complete", i);
    int nr = 0;
    const Region* rg = regions(&nr);
    CHECK(nr >= 8, "regions: %d", nr);
    for (int i = 0; i < nr; i++) {
        CHECK(rg[i].fmMhz >= rg[i].fmLoMhz && rg[i].fmMhz <= rg[i].fmHiMhz, "region %d: the FM frequency is in its band", i);
        CHECK(rg[i].fmDeemphUs == 50 || rg[i].fmDeemphUs == 75, "region %d: de-emphasis", i);
        CHECK(rg[i].bandPlan != nullptr, "region %d: band plan", i);
    }
    CHECK(clampRegion(-3) == 0 && clampRegion(999) == nr - 1, "region clamp");
    CHECK(std::strstr(radioBlurb("", "Generic RTL2832U OEM"), "RTL-SDR") && std::strstr(radioBlurb("HackRF One", "HackRF One 0000"), "HackRF"), "radio notes");
    CHECK(std::strstr(radioBlurb("", "rtl_tcp 192.168.1.5 (network)"), "RTL-SDR") != nullptr, "an rtl_tcp radio is explained");
    CHECK(*radioBlurb("", "Something new"), "an unknown radio still gets a line");

    CHECK(setupResumeStep(3, 6) == 3 && setupResumeStep(9, 6) == 5 && setupResumeStep(-1, 6) == 0, "the setup resumes within its steps");

    // the checkup
    auto has = [](const std::vector<CheckItem>& v, const char* word, Level lv) { for (const CheckItem& c : v) if (c.level == lv && std::strstr(c.text, word)) return true; return false; };
    SetupSummaryIn c;
    c.radio = true; c.radioOpened = true; c.antenna = AntWhip; c.goals = 1u << GoalListen; c.agcOn = true;
    std::vector<CheckItem> v = checkup(c);
    CHECK(has(v, "radio works", Ok) && has(v, "fine for FM", Ok) && !has(v, "airband", Tip), "whip for FM: fine");
    c.goals |= 1u << GoalAirband;
    v = checkup(c);
    CHECK(has(v, "airband", Tip), "whip for airband: a tip");
    c.goals = 1u << GoalHam;
    v = checkup(c);
    CHECK(has(v, "short wave", Warn), "whip for FT8: a warning");
    c.antenna = AntNone;
    v = checkup(c);
    CHECK(has(v, "Without an antenna", Warn), "no antenna");
    c = SetupSummaryIn();
    v = checkup(c);
    CHECK(has(v, "No radio", Tip), "no radio: the demo");
    c.radio = true; c.startError = "HackRF busy";
    v = checkup(c);
    CHECK(has(v, "did not start", Warn) && !has(v, "radio works", Ok), "a failed start");
    c = SetupSummaryIn(); c.radio = true; c.goals = 1u << GoalSat; c.location = false;
    v = checkup(c);
    CHECK(has(v, "location", Tip) && has(v, "Automatic gain is off", Tip), "satellites need the location; AGC off");
    c.location = true; c.agcOn = true;
    v = checkup(c);
    CHECK(!has(v, "location", Tip) && !has(v, "Automatic gain is off", Tip), "location given, gain automatic");
    for (const CheckItem& it : v) CHECK(!std::strchr(it.text, '!'), "checkup: no exclamation marks");

    std::printf(failures ? "FAILED: %d\n" : "learn: ok\n", failures);
    return failures ? 1 : 0;
}
