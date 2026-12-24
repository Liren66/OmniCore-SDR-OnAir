// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Analog TV keeps its lock: amateur TV (FM-ATV, AM-TV) and broadcast PAL from the transmit modes into the receiver for 40 seconds, with what a
// real radio adds (a carrier offset, a clock error, noise). Once the picture is locked it must stay locked: a user reported a picture that syncs,
// then loses sync after about 10 seconds and does not come back. The automatic gain, once settled, tries a neighbouring gain after 6, 12, 24 s
// (each one a level step the receiver hears), so the "probe" cases step the level the same way. Every change of state is printed with its time.
// The user saw the picture roll and then settle, again and again: a roll need not drop the lock, so the cases with the test card (rows that differ
// from each other) also follow where the picture sits: each frame's row brightness is matched against the one a second after the lock, and a
// shift of more than 2 rows is a roll.
#include "dect2/atv/atv_rx.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include "../common/jobs.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <utility>
#include <vector>
using namespace dect2;

using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

struct Case {
    const char* name;
    const char* mode;                         // transmit mode id
    std::map<std::string, double> opt;        // its settings
    double rate;                              // sample rate
    double offsetHz, ppm, snrDb;              // what the radio adds
    std::function<void(AtvReceiver&)> setup;
    std::vector<std::pair<double, double>> steps = {};   // at this time (s) the radio's gain becomes this many dB (a step, as the gain loop makes)
    bool rolls = false;                       // follow the picture's vertical position (the test card)
    double secs = 40;                         // how long
    bool quick = false;                       // in every run; the others only with ONAIR_TEST_LONG
};

// the brightness of each row, centred and scaled (a gain change does not move it)
static std::vector<float> rowProfile(const AtvFrame& f) {
    std::vector<float> p((size_t)f.height, 0.f);
    for (int y = 0; y < f.height; y++) {
        double s = 0;
        const uint8_t* r = f.rgba.data() + (size_t)y * f.width * 4;
        for (int x = 0; x < f.width; x++) s += r[4 * x] + r[4 * x + 1] + r[4 * x + 2];
        p[(size_t)y] = (float)(s / (3.0 * f.width));
    }
    double m = 0, v = 0;
    for (float a : p) m += a;
    m /= p.size();
    for (float a : p) v += (a - m) * (a - m);
    const float sd = (float)std::sqrt(v / p.size()) + 1e-3f;
    for (float& a : p) a = (a - (float)m) / sd;
    return p;
}

// rows the picture moved down against the reference (circular: a rolling picture wraps)
static int rowShift(const std::vector<float>& ref, const std::vector<float>& p) {
    const int h = (int)ref.size();
    if ((int)p.size() != h || h == 0) return 0;
    int best = 0; double bestE = 1e30;
    for (int d = -h / 2; d < h / 2; d++) {
        double e = 0;
        for (int y = 0; y < h; y++) e += std::fabs(p[(size_t)(((y + d) % h + h) % h)] - ref[(size_t)y]);
        if (e < bestE) { bestE = e; best = d; }
    }
    return best;
}

// 2^21 samples of unit Gaussian noise, shared by the cases; each block starts at a random place in it (drawing it anew for every one of a case's
// 800 million samples took longer than the receiver)
static const std::vector<cf32>& noiseTable() {
    static const std::vector<cf32> t = [] {
        std::vector<cf32> v(1u << 21);
        std::mt19937 rng(11);
        std::normal_distribution<float> nd(0, 1);
        for (auto& z : v) { const float a = nd(rng), b = nd(rng); z = cf32(a, b); }
        return v;
    }();
    return t;
}

static void run(const Case& c) {
    const double secs = c.secs;
    const TxModeSpec* m = txModeById(c.mode);
    CHECK(m, "%s: no transmit mode %s", c.name, c.mode);
    if (!m) return;
    TxRequest r;
    r.modeId = c.mode;
    r.audioSrc = 2; r.synth.modeOpt[3] = 4;   // a continuous 1 kHz tone
    txParamsApplyNumbers(txParams(*m, {}), c.opt, r);
    std::string err;
    // the clock error: the transmitter runs at rate * (1 + ppm), the receiver believes it is at rate
    auto tx = makeTxGenerator(*m, r, c.rate * (1 + c.ppm * 1e-6), err);
    CHECK(tx, "%s: no generator: %s", c.name, err.c_str());
    if (!tx) return;
    AtvReceiver rx;
    rx.setSilent(true);
    double logNow = 0, lockedAt = -1;
    int syncLosses = 0;   // every loss of line sync after the lock, from the receiver's log (the state is only seen a few times a second)
    const bool printLog = std::getenv("ONAIR_HOLD_LOG") != nullptr;
    rx.setLogCallback([&](const std::string& m) {
        if (printLog) jprintf("    log t=%6.2f  %s\n", logNow, m.c_str());
        if (lockedAt >= 0 && m.find("sync lost") != std::string::npos) syncLosses++;
    });
    c.setup(rx);
    rx.configure(c.rate);
    std::vector<cf32> x(65536);
    std::mt19937 rng(11);
    double sigPow = 0; size_t sigN = 0;
    const std::vector<cf32>& noise = noiseTable();
    std::complex<double> osc(1, 0);
    const std::complex<double> step = std::polar(1.0, 2 * M_PI * c.offsetHz / c.rate);
    uint64_t tseq = 0;
    int last = -1;
    double lostAt = -1, lostFor = 0;
    int drops = 0;
    uint64_t fseq = 0;
    std::vector<float> ref;
    int rollEvents = 0, curShift = 0, worstShift = 0;
    bool rolling = false;
    double rollFor = 0, rollFrom = -1;
    for (size_t done = 0; done < (size_t)(secs * c.rate); done += x.size()) {
        tx->generate(x.data(), x.size());
        if (sigN < 4) { for (auto& v : x) sigPow += std::norm(v); sigN++; }
        const float sd = (float)std::sqrt(sigPow / (sigN * x.size()) * std::pow(10.0, -c.snrDb / 10) / 2);
        const cf32* nz = noise.data() + rng() % (noise.size() - x.size());
        for (size_t i = 0; i < x.size(); i++) {
            const float oi = (float)osc.real(), oq = (float)osc.imag(), a = x[i].real(), b = x[i].imag();
            x[i] = cf32(a * oi - b * oq + sd * nz[i].real(), a * oq + b * oi + sd * nz[i].imag());
            osc = std::complex<double>(osc.real() * step.real() - osc.imag() * step.imag(), osc.real() * step.imag() + osc.imag() * step.real());
        }
        osc /= std::abs(osc);
        {
            const double tNow = (double)done / c.rate;
            double db = 0;
            for (const auto& st : c.steps) if (tNow >= st.first) db = st.second;
            if (db != 0) { const float g = (float)std::pow(10.0, db / 20); for (auto& v : x) v *= g; }
        }
        logNow = (double)(done + x.size()) / c.rate;
        rx.feed(x.data(), x.size());
        AtvTelemetry t;
        if (!rx.telemetry(t, tseq)) continue;
        tseq = t.seq;
        const double now = (double)(done + x.size()) / c.rate;
        if (t.state != last) {
            jprintf("  %-24s t=%6.2f s  state %d (lines %d, line lock %s, sync detector %s)\n", c.name, now, t.state, t.lines,
                   t.state >= 1 ? "yes" : "no", t.syncDetector ? "on" : "off");
            if (t.state == 2 && lockedAt < 0) lockedAt = now;
            if (lockedAt >= 0 && last == 2 && t.state < 2) { drops++; lostAt = now; }
            if (lostAt >= 0 && t.state == 2 && last < 2) { lostFor += now - lostAt; lostAt = -1; }
            last = t.state;
        }
        if (c.rolls) {
            auto f = rx.frame(fseq);
            if (f && !f->untuned && f->height > 0 && lockedAt >= 0) {
                if (ref.empty()) { if (now >= lockedAt + 1) ref = rowProfile(*f); }
                else {
                    const int d = rowShift(ref, rowProfile(*f));
                    const bool r = std::abs(d) > 2;
                    if (r != rolling || (r && std::abs(d - curShift) > 20))
                        jprintf("  %-24s t=%6.2f s  picture %s (%+d rows)\n", c.name, now, r ? "moved" : "back in place", d);
                    if (r && !rolling) { rollEvents++; rollFrom = now; }
                    if (!r && rolling) rollFor += now - rollFrom;
                    rolling = r; curShift = d;
                    worstShift = std::max(worstShift, std::abs(d));
                }
            }
        }
    }
    if (rolling) rollFor += secs - rollFrom;
    if (lostAt >= 0) lostFor += secs - lostAt;
    jprintf("%-24s locked at %.2f s, %d drops, %.2f s without a picture after the lock, line sync lost %d times\n", c.name, lockedAt, drops, lostFor, syncLosses);
    CHECK(syncLosses == 0, "%s: line sync was lost %d times after the lock", c.name, syncLosses);
    CHECK(lockedAt >= 0 && lockedAt < 5, "%s: no lock within 5 s (at %.2f s)", c.name, lockedAt);
    CHECK(drops == 0, "%s: the lock was lost %d times after it was found (%.2f s without a picture)", c.name, drops, lostFor);
    if (c.rolls) {
        jprintf("%-24s picture moved %d times, %.2f s out of place, at most %d rows\n", c.name, rollEvents, rollFor, worstShift);
        CHECK(!ref.empty(), "%s: no picture to follow", c.name);
        CHECK(rollEvents == 0, "%s: the picture rolled %d times after the lock (%.2f s, up to %d rows)", c.name, rollEvents, rollFor, worstShift);
    }
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    const bool longRun = std::getenv("ONAIR_TEST_LONG") != nullptr;
    const std::vector<std::pair<double, double>> probes10 = {{2, 6}, {3, 0}, {4, -6}, {5, 0}, {6, 6}, {7, 6}, {8, -12}};   // the probes, closer together
    std::vector<std::pair<double, double>> fade10;   // a step every 0.5 s: 0, -3, -6, -3, 0, +2, -4, -8, -4, 0 dB, from 1 s
    for (int i = 0; i < 18; i++) fade10.push_back({1 + 0.5 * i, (double)std::vector<int>{0, -3, -6, -3, 0, 2, -4, -8, -4, 0}[(size_t)(i % 10)]});
    const char* only = std::getenv("ONAIR_HOLD_ONLY");   // only the cases whose name contains this (e.g. "card")
    const auto fm = [](AtvReceiver& rx) { rx.setModulation(1); rx.setFmEmphasis(1); rx.setFmSound(-1); };
    const auto none = [](AtvReceiver&) {};
    const Case cases[] = {
        { "FM-ATV clean",          "hamtv", {{"atv.pattern", 1}},                         20e6,     0,  0, 60, fm },
        { "FM-ATV radio",          "hamtv", {{"atv.pattern", 1}},                         20e6, 35e3, 12, 25, fm },
        { "AM-TV clean",           "hamtv", {{"atv.pattern", 1}, {"hamtv.signal", 1}},    10e6,     0,  0, 60, none },
        { "AM-TV radio",           "hamtv", {{"atv.pattern", 1}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 30, none },
        // the gain loop's probes: a step to a neighbour gain, held about a second, then back (or kept), at 6, 12 and 24 s
        { "AM-TV gain probes",     "hamtv", {{"atv.pattern", 1}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 30, none,
          {{6, 6}, {7, 0}, {12, -6}, {13, 0}, {24, 6}, {25, 6}, {30, -12}} },
        { "FM-ATV gain probes",    "hamtv", {{"atv.pattern", 1}},                         20e6, 35e3, 12, 25, fm,
          {{6, 6}, {7, 0}, {12, -6}, {13, 0}, {24, 6}, {25, 6}, {30, -12}} },
        // the test card: does the picture stay where it is (no roll), with and without the probes
        { "AM-TV card radio",      "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 30, none, {}, true },
        { "FM-ATV card radio",     "hamtv", {{"atv.pattern", 0}},                         20e6, 35e3, 12, 25, fm, {}, true },
        { "AM-TV card probes",     "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 30, none,
          {{6, 6}, {7, 0}, {12, -6}, {13, 0}, {24, 6}, {25, 6}, {30, -12}}, true },
        { "FM-ATV card probes",    "hamtv", {{"atv.pattern", 0}},                         20e6, 35e3, 12, 25, fm,
          {{6, 6}, {7, 0}, {12, -6}, {13, 0}, {24, 6}, {25, 6}, {30, -12}}, true },
        { "PAL B/G card weak",     "atv",   {{"atv.pattern", 0}},                         10e6, 35e3, 12, 18, none, {}, true },
        // what a real amateur TV path adds beyond a clean level: a weak signal, slow fading, a camera's loose clock
        { "AM-TV card weak",       "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 14, none, {}, true },
        { "FM-ATV card weak",      "hamtv", {{"atv.pattern", 0}},                         20e6, 35e3, 12, 11, fm, {}, true },
        { "AM-TV card fading",     "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 24, none, {{1.0, 0}, {1.5, -3}, {2.0, -6}, {2.5, -3}, {3.0, 0}, {3.5, 2}, {4.0, -4}, {4.5, -8}, {5.0, -4}, {5.5, 0}, {6.0, 0}, {6.5, -3}, {7.0, -6}, {7.5, -3}, {8.0, 0}, {8.5, 2}, {9.0, -4}, {9.5, -8}, {10.0, -4}, {10.5, 0}, {11.0, 0}, {11.5, -3}, {12.0, -6}, {12.5, -3}, {13.0, 0}, {13.5, 2}, {14.0, -4}, {14.5, -8}, {15.0, -4}, {15.5, 0}, {16.0, 0}, {16.5, -3}, {17.0, -6}, {17.5, -3}, {18.0, 0}, {18.5, 2}, {19.0, -4}, {19.5, -8}, {20.0, -4}, {20.5, 0}, {21.0, 0}, {21.5, -3}, {22.0, -6}, {22.5, -3}, {23.0, 0}, {23.5, 2}, {24.0, -4}, {24.5, -8}, {25.0, -4}, {25.5, 0}, {26.0, 0}, {26.5, -3}, {27.0, -6}, {27.5, -3}, {28.0, 0}, {28.5, 2}, {29.0, -4}, {29.5, -8}, {30.0, -4}, {30.5, 0}, {31.0, 0}, {31.5, -3}, {32.0, -6}, {32.5, -3}, {33.0, 0}, {33.5, 2}, {34.0, -4}, {34.5, -8}, {35.0, -4}, {35.5, 0}, {36.0, 0}, {36.5, -3}, {37.0, -6}, {37.5, -3}, {38.0, 0}, {38.5, 2}}, true },
        { "FM-ATV card fading",    "hamtv", {{"atv.pattern", 0}},                         20e6, 35e3, 12, 18, fm, {{1.0, 0}, {1.5, -3}, {2.0, -6}, {2.5, -3}, {3.0, 0}, {3.5, 2}, {4.0, -4}, {4.5, -8}, {5.0, -4}, {5.5, 0}, {6.0, 0}, {6.5, -3}, {7.0, -6}, {7.5, -3}, {8.0, 0}, {8.5, 2}, {9.0, -4}, {9.5, -8}, {10.0, -4}, {10.5, 0}, {11.0, 0}, {11.5, -3}, {12.0, -6}, {12.5, -3}, {13.0, 0}, {13.5, 2}, {14.0, -4}, {14.5, -8}, {15.0, -4}, {15.5, 0}, {16.0, 0}, {16.5, -3}, {17.0, -6}, {17.5, -3}, {18.0, 0}, {18.5, 2}, {19.0, -4}, {19.5, -8}, {20.0, -4}, {20.5, 0}, {21.0, 0}, {21.5, -3}, {22.0, -6}, {22.5, -3}, {23.0, 0}, {23.5, 2}, {24.0, -4}, {24.5, -8}, {25.0, -4}, {25.5, 0}, {26.0, 0}, {26.5, -3}, {27.0, -6}, {27.5, -3}, {28.0, 0}, {28.5, 2}, {29.0, -4}, {29.5, -8}, {30.0, -4}, {30.5, 0}, {31.0, 0}, {31.5, -3}, {32.0, -6}, {32.5, -3}, {33.0, 0}, {33.5, 2}, {34.0, -4}, {34.5, -8}, {35.0, -4}, {35.5, 0}, {36.0, 0}, {36.5, -3}, {37.0, -6}, {37.5, -3}, {38.0, 0}, {38.5, 2}}, true },
        { "AM-TV card 150 ppm",    "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 150, 30, none, {}, true },
        { "FM-ATV card 150 ppm",   "hamtv", {{"atv.pattern", 0}},                         20e6, 35e3, 150, 25, fm, {}, true },
        // every run: 10 s each, the same impairments closer together
        { "AM-TV quick probes",    "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 30, none, probes10, true, 10, true },
        { "FM-ATV quick probes",   "hamtv", {{"atv.pattern", 0}},                         20e6, 35e3, 12, 25, fm, probes10, true, 10, true },
        { "AM-TV quick fading",    "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 12, 24, none, fade10, true, 10, true },
        { "PAL B/G quick fading",  "atv",   {{"atv.pattern", 0}},                         10e6, 35e3, 12, 24, none, fade10, true, 10, true },
        { "AM-TV quick 150 ppm",   "hamtv", {{"atv.pattern", 0}, {"hamtv.signal", 1}},    10e6, 35e3, 150, 30, none, {}, true, 10, true },
    };
    testjobs::Jobs jobs;   // each case has its own transmitter and receiver
    for (const Case& c : cases)
        if ((c.quick || longRun || only) && (!only || std::string(c.name).find(only) != std::string::npos))
            jobs.add([&c] { run(c); fprintf(stdout, "[%s: done]\n", c.name); });   // at once, so a time-out still shows how far it got
    jobs.run();
    printf(fails ? "atv holdlock: %d FAILED\n" : "atv holdlock: all passed\n", fails.load());
    return fails ? 1 : 0;
}
