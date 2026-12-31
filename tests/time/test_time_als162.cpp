// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ALS162 (162 kHz, phase modulated): the code table against two minutes written by hand from the published table (not by the encoder); the
// receiver on the test signal with noise at several levels and many starts, a frequency and sample clock error of 50 ppm, fades, impulses
// and lost samples: the right time or none, never a wrong one; nothing from noise, a plain carrier or an AM broadcast.
#include "dect2/common/stable_random.h"
#include "dect2/time/als162_phase.h"
#include "dect2/time/time_gen.h"
#include "dect2/time/time_proto.h"
#include "dect2/time/time_rx.h"
#include "dect2/time/time_tel.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::timesig;
#include "../common/test_util.h"
#include "../common/test_long.h"

static std::vector<uint8_t> minuteWith(std::initializer_list<int> ones) {
    std::vector<uint8_t> s(60, S0);
    for (int i : ones) s[(size_t)i] = S1;
    s[59] = SNone;
    return s;
}

static void codeTable() {
    CHECK(als162Element(-0.05) == 0 && als162Element(0.05) == 0 && std::fabs(als162Element(-0.025) - 1) < 1e-9 && std::fabs(als162Element(0.025) + 1) < 1e-9
          && std::fabs(als162Element(0)) < 1e-9, "element: +1 rad at -25 ms, -1 rad at +25 ms, zero on the second");
    // Monday 2026-07-13 21:47 CEST, the day before the 14 July holiday
    // minute 47 = 1+2+4+40 (21 22 23 27), hour 21 = 1+20 (29 34), day 13 = 1+2+10 (36 37 40), weekday 1 (42), month 7 = 1+2+4 (45 46 47),
    // year 26 = 2+4+20 (51 52 55); every parity group has an even count, 28 / 35 / 58 = 0; 16 ones in 21..58: weight 16 (second 6)
    const std::vector<uint8_t> a = minuteWith({6, 13, 17, 20, 21, 22, 23, 27, 29, 34, 36, 37, 40, 42, 45, 46, 47, 51, 52, 55});
    Fields f;
    CHECK(decodeMinute(Als162, a.data(), f, 2026), "hand-made summer minute rejected");
    CHECK(f.minute == 47 && f.hour == 21 && f.day == 13 && f.weekday == 1 && f.month == 7 && f.year == 2026, "date and time");
    CHECK(f.dst == 1 && f.utcOffsetMin == 120 && f.holidayEve && !f.holiday && !f.leapAnnounce && !f.dstAnnounce && !f.reservedBit, "flags");
    const int64_t utc = daysFromCivil(2026, 7, 13) * 86400 + 19 * 3600 + 46 * 60;   // the minute it is received in
    CHECK(f.utcMinute == utc, "utc minute");
    CHECK(fieldsText(f, Als162) == "2026-07-13 19:47 UTC (21:47 CEST), public holiday tomorrow", "text '%s'", fieldsText(f, Als162).c_str());
    EncodeOpts eo;
    eo.holidayEve = true;
    CHECK(encodeMinute(Als162, utc, eo) == a, "the encoder against the hand-made minute");
    // Friday 2026-12-25 08:05 CET: a leap second announced (second 1), a holiday (14), the summer-time change bit (16), CET (18)
    // minute 5 = 1+4 (21 23), hour 8 (32) and its parity (35), day 25 = 1+4+20 (36 38 41), weekday 5 (42 44), month 12 = 2+10 (46 49),
    // year 26 (51 52 55); 14 ones in 21..58: weights 2+4+8 (seconds 3 4 5)
    const std::vector<uint8_t> b = minuteWith({1, 3, 4, 5, 14, 16, 18, 20, 21, 23, 32, 35, 36, 38, 41, 42, 44, 46, 49, 51, 52, 55});
    Fields g;
    CHECK(decodeMinute(Als162, b.data(), g, 2026), "hand-made winter minute rejected");
    CHECK(g.minute == 5 && g.hour == 8 && g.day == 25 && g.weekday == 5 && g.month == 12 && g.utcOffsetMin == 60 && g.holiday && g.dstAnnounce && g.leapAnnounce
          && g.leapSign == 1, "winter fields");
    std::vector<uint8_t> c = b;
    c[1] = S0; c[2] = S1;
    CHECK(decodeMinute(Als162, c.data(), g, 2026) && g.leapAnnounce && g.leapSign == -1, "negative leap second");
    // every single wrong bit of seconds 0, 3 - 12, 17 - 58 is rejected; so is a pair inside one parity group (the count of ones catches it)
    for (int i = 0; i < 59; i++) {
        if ((i >= 1 && i <= 2) || (i >= 13 && i <= 16)) continue;
        std::vector<uint8_t> w = a;
        w[(size_t)i] ^= 1;
        CHECK(!decodeMinute(Als162, w.data(), g, 2026), "a wrong bit %d was accepted", i);
    }
    std::vector<uint8_t> w = a;
    w[21] = S0; w[22] = S0;
    CHECK(!decodeMinute(Als162, w.data(), g, 2026), "two wrong bits in the minute group");
    w = a; w[59] = S0;
    CHECK(!decodeMinute(Als162, w.data(), g, 2026), "an element in second 59");
}

// seconds that could not be read: the checks of the code fill them, or the minute is refused; never another time
static void lostSeconds() {
    const std::vector<uint8_t> a = minuteWith({6, 13, 17, 20, 21, 22, 23, 27, 29, 34, 36, 37, 40, 42, 45, 46, 47, 51, 52, 55});
    Fields right, g;
    CHECK(decodeMinute(Als162, a.data(), right, 2026), "the whole minute");
    CHECK(!decodeMinute(Als162, minuteWith({0}).data(), g, 2026) && !decodeMinuteLost(minuteWith({0}).data(), g, 2026), "a wrong minute without lost seconds");
    int single = 0;
    for (int i = 0; i < 59; i++) {
        std::vector<uint8_t> w = a;
        w[(size_t)i] = SUnknown;
        CHECK(!decodeMinute(Als162, w.data(), g, 2026), "second %d lost: the plain decoder took it", i);
        single += decodeMinuteLost(w.data(), g, 2026) && g.utcMinute == right.utcMinute;
    }
    CHECK(single == 59, "one lost second: %d of 59 filled", single);
    std::mt19937 rng(4);
    int filled = 0;
    for (int k = 0; k < 4000; k++) {
        std::vector<uint8_t> w = a;
        for (int n = 0; n < 4; n++) w[rng() % 59] = SUnknown;
        if (!decodeMinuteLost(w.data(), g, 2026)) continue;
        filled++;
        CHECK(g.utcMinute == right.utcMinute, "four lost seconds gave another time");
    }
    CHECK(filled > 3000, "four lost seconds: %d of 4000 filled", filled);
    std::vector<uint8_t> w = a;
    w[59] = SUnknown;
    CHECK(!decodeMinuteLost(w.data(), g, 2026), "second 59 lost");
    w = a;
    for (int i = 22; i < 27; i++) w[(size_t)i] = SUnknown;
    CHECK(!decodeMinuteLost(w.data(), g, 2026), "five lost seconds");
}

// ------------------------------------------------------------------ reception
struct Trial {
    double snr = 40, cfo = 0, ppm = 0, secs = 140, rate = 48000;
    uint32_t seed = 1;
    double start = 0;    // UTC of the first sample; 0: 2026-10-12 14:00 plus a random part of an hour
    double drift = 0;    // carrier drift, Hz/s
    std::function<void(std::vector<cf32>&, size_t from)> hit;   // impairment, per block
};
struct Result { int correct = 0, wrong = 0, reports = 0; TimeTelemetry last; };

static Result receive(const Trial& tr) {
    std::mt19937 rng(tr.seed * 7919u + 11u);
    TimeGenConfig c;
    c.station = Als162; c.rate = tr.rate; c.snrDb = tr.snr; c.cfoHz = tr.cfo; c.clockPpm = tr.ppm; c.seed = tr.seed;
    c.dialOffsetHz = -timeTuning().tuneOffsetHz;
    c.startUtc = tr.start != 0 ? tr.start : (double)(daysFromCivil(2026, 10, 12) * 86400 + 14 * 3600) + (double)(rng() % 3600000u) / 1000.0;
    double la, lo;
    stationSite(Als162, la, lo);
    c.delayMs = propagationMs(Als162, distanceKm(54.687, 25.280, la, lo));
    TimeGenerator g(c);
    TimeReceiver r;
    r.configure(c.rate);
    r.setSignalOffset(c.dialOffsetHz);
    r.setStation(Als162);
    r.setClockMode(2, c.startUtc);
    r.setReceiverLocation(54.687, 25.280, true);
    std::vector<cf32> buf(4800);
    Result out;
    uint64_t seq = 0;
    for (size_t done = 0; done < (size_t)(tr.secs * c.rate); done += buf.size()) {
        g.generate(buf.data(), buf.size());
        if (tr.drift != 0)
            for (size_t i = 0; i < buf.size(); i++) {
                const double s = (double)(done + i) / c.rate;
                const double ph = std::remainder(3.14159265358979 * tr.drift * s * s, 2 * 3.14159265358979);
                buf[i] *= cf32((float)std::cos(ph), (float)std::sin(ph));
            }
        if (tr.hit) tr.hit(buf, done);
        r.feed(buf.data(), buf.size());
        TimeTelemetry t;
        if (!r.telemetry(t, seq)) continue;
        seq = t.seq;
        if (t.timeValid) {
            const double expect = c.startUtc + t.timeSec - c.delayMs * 1e-3;
            out.reports++;
            if (std::fabs(t.utcNow - expect) < 1.5) out.correct++; else out.wrong++;
        }
        out.last = std::move(t);
    }
    return out;
}

// n starts: how many ended with the right time; a wrong one anywhere is a failure
static int starts(const char* what, Trial tr, int n) {
    int got = 0;
    for (int i = 0; i < n; i++) {
        tr.seed = 100 + (uint32_t)i;
        const Result r = receive(tr);
        CHECK(r.wrong == 0, "%s start %d: a wrong time (%d reports)", what, i, r.wrong);
        got += r.last.timeValid && r.wrong == 0;
    }
    printf("%-34s %d of %d starts give the time\n", what, got, n);
    return got;
}

static void clean() {
    Trial tr;
    tr.secs = 200; tr.rate = 256000;
    const Result r = receive(tr);
    const TimeTelemetry& t = r.last;
    printf("clean: %s, ok %llu bad %llu, offset %+.2f ms, tick %.2f ms rms, depth %.2f, other data %.2f rad\n", timeSummary(t).c_str(), (unsigned long long)t.blocksOk,
           (unsigned long long)t.blocksBad, t.clockOffsetAvgMs, t.tickJitterMs, t.depth, t.alsExtraRad);
    CHECK(t.timeValid && t.confirmed && t.blocksOk >= 2 && t.blocksBad == 0 && r.wrong == 0, "clean reception");
    CHECK(std::fabs(t.clockOffsetAvgMs) < 1.0 && t.tickJitterMs < 0.5, "second mark %.2f ms, jitter %.2f", t.clockOffsetAvgMs, t.tickJitterMs);
    CHECK(t.depth > 0.9 && t.depth <= 1.0, "element depth %.2f", t.depth);
    CHECK(t.alsExtraRad > 0.2 && t.alsExtraRad < 0.7, "other data seen: %.2f rad", t.alsExtraRad);
    CHECK(t.fields.dst == 1 && t.fields.utcOffsetMin == 120 && t.fields.weekday == 1 && t.fields.day == 12 && t.fields.month == 10 && t.fields.year == 2026, "fields");
}

// reception across local midnight: minute, hour, day and weekday turn over; in winter the year too
static void rollover() {
    struct C { const char* what; int y, m, d, utcHour, year, month, day, weekday, dst, offset; };
    for (const C k : {C{"summer midnight", 2026, 10, 12, 21, 2026, 10, 13, 2, 1, 120}, C{"winter new year", 2026, 12, 31, 22, 2027, 1, 1, 5, 0, 60}}) {
        Trial tr;
        tr.snr = 20; tr.secs = 240;
        tr.start = (double)(daysFromCivil(k.y, k.m, k.d) * 86400 + k.utcHour * 3600 + 58 * 60) + 30.25;
        const Result r = receive(tr);
        const Fields& f = r.last.fields;
        printf("%s: %s\n", k.what, fieldsText(f, Als162).c_str());
        CHECK(r.last.timeValid && r.wrong == 0 && r.last.blocksBad == 0, "%s: reception", k.what);
        CHECK(f.year == k.year && f.month == k.month && f.day == k.day && f.hour == 0 && f.weekday == k.weekday, "%s: date and hour", k.what);
        CHECK(f.dst == k.dst && f.utcOffsetMin == k.offset, "%s: summer / winter flag", k.what);
    }
}

static void noiseAndErrors() {
    const int n = testLongPick(10, 40);
    Trial tr;
    for (double snr : {10.0, 3.0, 0.0}) {
        tr.snr = snr;
        char w[64];
        snprintf(w, sizeof w, "%.0f dB in 1 kHz", snr);
        CHECK(starts(w, tr, n) == n, "%s", w);
    }
    if (testLong()) for (double snr : {-3.0, -6.0}) {   // past the threshold: any number, but no wrong time
        tr.snr = snr;
        char w[64];
        snprintf(w, sizeof w, "%.0f dB in 1 kHz", snr);
        starts(w, tr, n);
    }
    // +-50 Hz of tuning error, 50 ppm of the sample clock of a sound card, and the sample clock of a sound card; 700 Hz stands for a converter in front of the radio
    struct E { double cfo, ppm; };
    for (const E e : {E{50, 50}, E{-50, -50}, E{700, 50}, E{-850, -50}}) {
        Trial t;
        t.snr = 10; t.cfo = e.cfo; t.ppm = e.ppm;
        char w[64];
        snprintf(w, sizeof w, "10 dB, %+.1f Hz, %+.0f ppm", e.cfo, e.ppm);
        const int m = testLongPick(2, 40);
        CHECK(starts(w, t, m) == m, "%s", w);
    }
    for (double drift : {0.05, -0.05}) {   // a radio warming up: 10 Hz over the run
        Trial t;
        t.snr = 10; t.secs = 200; t.drift = drift;
        char w[64];
        snprintf(w, sizeof w, "10 dB, drift %+.2f Hz/s", drift);
        const int m = testLongPick(2, 40);
        CHECK(starts(w, t, m) == m, "%s", w);
    }
}

static void impairments() {
    const int n = testLongPick(3, 40);
    {   // fades to a tenth of the level (-20 dB) every 11 s
        Trial t;
        t.snr = 20; t.secs = 200;
        t.hit = [](std::vector<cf32>& b, size_t from) {
            for (size_t i = 0; i < b.size(); i++) b[i] *= (float)(0.55 + 0.45 * std::sin((double)(from + i) / 48000.0 * 2 * 3.14159265358979 / 11.0));
        };
        CHECK(starts("fades to -20 dB", t, n) >= n - n / 10, "fades");
    }
    {   // impulses 20 times the carrier, 1 ms long, about three a second
        Trial t;
        t.snr = 20;
        auto rng = std::make_shared<std::mt19937>(5);
        t.hit = [rng](std::vector<cf32>& b, size_t) {
            if ((*rng)() % 3) return;
            const size_t at = (*rng)() % (b.size() - 48);
            for (size_t i = at; i < at + 48; i++) b[i] += cf32(6.f * (((*rng)() & 1) ? 1.f : -1.f), 6.f);
        };
        CHECK(starts("impulses", t, n) == n, "impulses");
    }
    {   // lost samples: zeros for 20 ms - 2 s, about every 25 s
        Trial t;
        t.snr = 20; t.secs = 240;
        auto rng = std::make_shared<std::mt19937>(9);
        auto left = std::make_shared<size_t>(0);
        t.hit = [rng, left](std::vector<cf32>& b, size_t) {
            if (*left == 0 && (*rng)() % 250 == 0) *left = 960 + (*rng)() % 95040;
            for (size_t i = 0; i < b.size() && *left > 0; i++, --*left) b[i] = 0;
        };
        CHECK(starts("lost samples", t, n) >= n - n / 10, "lost samples");
    }
}

// signals that carry no time code: ten minutes each
static void nothing() {
    for (const char* kind : {"noise", "plain carrier", "AM broadcast"}) {
        TimeReceiver r;
        r.configure(48000);
        r.setSignalOffset(-12000);
        r.setStation(Als162);
        r.setClockMode(2, 1.7e9);
        std::mt19937 rng(3);
        dect2::normal_distribution<float> nd(0.f, 1.f);
        std::vector<cf32> buf(4800);
        uint64_t seq = 0, ok = 0;
        bool valid = false;
        int state = 0;
        double ph = 0;
        const double secs = testLongPick(150.0, 600.0);
        for (size_t done = 0; done < (size_t)(secs * 48000); done += buf.size()) {
            for (size_t i = 0; i < buf.size(); i++) {
                const double t = (double)(done + i) / 48000.0;
                ph = std::remainder(ph - 2 * 3.14159265358979 * 12000 / 48000, 2 * 3.14159265358979);
                double a = 0.3;
                if (!std::strcmp(kind, "noise")) a = 0;
                // programme audio: tones that come and go, syllable bursts about 4 a second
                else if (!std::strcmp(kind, "AM broadcast")) a *= 1 + 0.4 * std::sin(2 * 3.14159265358979 * 310 * t) * (std::sin(2 * 3.14159265358979 * 4 * t) > 0)
                                                               + 0.3 * std::sin(2 * 3.14159265358979 * 1.0 * t) + 0.2 * std::sin(2 * 3.14159265358979 * 47 * t);
                buf[i] = cf32((float)(a * std::cos(ph)), (float)(a * std::sin(ph))) + cf32(nd(rng), nd(rng)) * (std::strcmp(kind, "noise") ? 0.01f : 0.05f);
            }
            r.feed(buf.data(), buf.size());
            TimeTelemetry t;
            if (!r.telemetry(t, seq)) continue;
            seq = t.seq; ok = t.blocksOk; valid |= t.timeValid; state = std::max(state, t.state);
        }
        printf("%-14s for %.0f s: state %d, ok %llu, time %d\n", kind, secs, state, (unsigned long long)ok, valid);
        CHECK(!valid && ok == 0 && state == 0, "%s: something was found", kind);
    }
}

int main() {
    CHECK(stationForKhz(162, Msf) == Als162 && std::string(stationName(Als162)) == "ALS162" && stationKhz(Als162) == 162, "station by frequency");
    codeTable();
    lostSeconds();
    clean();
    rollover();
    noiseAndErrors();
    impairments();
    nothing();
    return testSummary("time als162");
}
