// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The HDZero receiver on the test signal: all modes, the faults of a real path, lost samples, and signals that are something else.
#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/hdzero/hdzero_rx.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stable_random.h"
#include "dect2/common/stage_prof.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
using namespace dect2;
using namespace dect2::hdzero;
using State = Telemetry::State;

static uint32_t mix(uint32_t x) { x ^= x >> 16; x *= 0x7feb352d; x ^= x >> 15; x *= 0x846ca68b; return x ^ x >> 16; }
static uint8_t cellOf(uint64_t pic, size_t i) { return (uint8_t)(mix((uint32_t)(pic * 1000003 + i)) >> 13 & 15); }

struct Result {
    int pictures = 0, whole = 0, named = 0, wrongWhole = 0, status = 0, text = 0;
    uint64_t wrong = 0, compared = 0;
    double lockAt = -1, backAt = -1;   // seconds
    bool everLocked = false, everWide = false;
    Telemetry t;
    double share() const { return compared ? (double)wrong / (double)compared : 1; }
};

static std::vector<cf32> make(const GenConfig& g, int frames, int* sentCells = nullptr) {
    Generator gen(g, [](uint64_t pic, std::vector<uint8_t>& c) { for (size_t i = 0; i < c.size(); i++) c[i] = cellOf(pic, i); });
    Status st;
    st.format = gen.mode().status; st.controller = "BTFL"; st.aspect = 169; st.version = {1, 2, 3};
    TextRow row;
    row.row = 4; row.columns = 50; row.chars.assign(50, -1);
    for (int c = 10; c < 20; c++) row.chars[(size_t)c] = 'A' + c;
    std::vector<cf32> x;
    for (int i = 0; i < frames; i++) { if (i % 2 == 0) { gen.queue(statusPacket(st)); gen.queue(textPacket(row)); } gen.next(x); }
    if (sentCells) for (int i = 0; i < 3; i++) sentCells[i] = gen.cellsSent((uint64_t)i);
    return x;
}

static Result receive(const std::vector<cf32>& x, double rate, ModeId mode, const int* sent = nullptr, double gapEnd = -1) {
    Result r;
    Receiver rx(rate);
    double now = 0;
    rx.onStatus = [&](const Status& s) { if (s.controller == "BTFL" && s.aspect == 169) r.status++; };
    rx.onText = [&](const TextRow& t) { if (t.row == 4 && t.columns == 50 && t.chars[12] == 'A' + 12) r.text++; };
    rx.onPicture = [&](const Picture& p) {
        r.pictures++; r.whole += p.whole; r.named += p.mode->id == mode;
        // which picture it is: the one that agrees best at its start
        uint64_t pic = 0;
        int best = -1;
        for (uint64_t c = 0; c < 80; c++) { int same = 0; for (size_t i = 0; i < 400; i++) same += p.cells[i] == cellOf(c, i); if (same > best) { best = same; pic = c; } }
        uint64_t wrong = 0;
        size_t l = 0;
        for (int i = 0; i < p.sent; i++) {
            while (l < p.lost.size() && i >= p.lost[l].second) l++;
            if (l < p.lost.size() && i >= p.lost[l].first) continue;
            r.compared++; wrong += p.cells[i] != cellOf(pic, (size_t)i);
        }
        r.wrong += wrong;
        if (p.whole && (wrong > (uint64_t)p.sent / 10 || (sent && p.sent != sent[pic % 3]))) r.wrongWhole++;
        if (p.whole && gapEnd >= 0 && now > gapEnd && r.backAt < 0 && wrong * 20 < (uint64_t)p.sent) r.backAt = now - gapEnd;
    };
    for (size_t i = 0; i < x.size(); i += 5000) {
        const size_t n = std::min<size_t>(5000, x.size() - i);
        rx.push(&x[i], n);
        now = (double)(i + n) / rate;
        const State s = rx.telemetry().state;
        if (s == State::Locked && r.lockAt < 0) r.lockAt = now;
        r.everLocked |= s == State::Locked; r.everWide |= s == State::TooWide;
    }
    r.t = rx.telemetry();
    return r;
}

static void clean() {
    for (const Mode& m : kModes) for (double rate : {40e6, 20e6}) {
        if (rate == 20e6 && !m.narrow) continue;
        GenConfig g;
        g.mode = m.id; g.rateHz = rate; g.levelRatio = m.id == ModeId::P540x90 ? 3 : 2;
        int sent[3];
        const Result r = receive(make(g, m.frameSymbols > 800 ? 6 : 8, sent), rate, m.id, sent);
        const double off = (m.narrow ? kNarrowRate : kWideRate) / kFft;
        printf("%s at %.0f Msps: lock %.1f ms, %d pictures, %d whole, %llu wrong, MER %.1f dB, ratio %d, %.0f Hz, %.2f ppm\n", m.name, rate / 1e6, r.lockAt * 1e3, r.pictures, r.whole, (unsigned long long)r.wrong,
               r.t.merDb, r.t.levelRatio, r.t.offsetHz, r.t.clockPpm);
        CHECK(r.pictures >= (m.frameSymbols > 800 ? 4 : 6) && r.whole == r.pictures && r.wrong == 0 && r.wrongWhole == 0, "%s: %d pictures, %d whole, %llu cells wrong", m.name, r.pictures, r.whole, (unsigned long long)r.wrong);
        CHECK(r.named == r.pictures && r.t.mode == m.id && r.t.narrow == m.narrow && r.t.levelRatio == (int)g.levelRatio, "%s: %d named right, ratio %d", m.name, r.named, r.t.levelRatio);
        CHECK(r.status >= 1 && r.text >= 1 && r.t.badPackets == 0, "%s: %d status, %d text, %d bad", m.name, r.status, r.text, (int)r.t.badPackets);
        CHECK(std::fabs(r.t.offsetHz - off) < 50 && !r.t.swapped && r.t.lostSymbols < 8 && r.t.constellation.size() == 512, "%s: %.0f Hz, %d lost", m.name, r.t.offsetHz, (int)r.t.lostSymbols);
    }
}

static GenConfig path(ModeId id, double rate, double snr, uint32_t seed) {
    GenConfig g;
    g.mode = id; g.rateHz = rate; g.snrDb = snr; g.offsetHz = 60e3; g.clockPpm = 20; g.echoDb = -10; g.echoUs = 0.6; g.echoTurns = 0.13 * seed; g.swapIq = true; g.seed = seed;
    return g;
}
static void impaired() {
    for (const ModeId id : {ModeId::P720x60, ModeId::P540x60}) {
        const bool narrow = id == ModeId::P540x60;
        const double rate = narrow ? 20e6 : 30e6;
        for (uint32_t seed = 1; seed <= (narrow ? 4u : 8u); seed++) {
            const Result r = receive(make(path(id, rate, 25, seed), 6), rate, id);
            const double want = -(60e3 + (narrow ? kNarrowRate : kWideRate) / kFft);
            if (seed <= 2) printf("path at 25 dB, seed %u: lock %.1f ms, %d pictures, %d whole, %.4f %% wrong, MER %.1f dB, %.0f Hz, %.2f ppm\n", seed, r.lockAt * 1e3, r.pictures, r.whole, 100 * r.share(), r.t.merDb, r.t.offsetHz, r.t.clockPpm);
            CHECK(r.lockAt > 0 && r.lockAt < 0.15 && r.pictures >= 4 && r.whole == r.pictures && r.named == r.pictures && r.share() <= 0.005, "seed %u: lock %.1f ms, %d pictures, %d whole, %.3f %% wrong", seed, r.lockAt * 1e3,
                  r.pictures, r.whole, 100 * r.share());
            CHECK(r.t.swapped && std::fabs(r.t.offsetHz - want) < 300 && std::fabs(r.t.clockPpm - 20) < 3 && r.status >= 1, "seed %u: %.0f Hz, %.2f ppm, %d status", seed, r.t.offsetHz, r.t.clockPpm, r.status);
        }
        for (double snr : {20.0, 16.0}) {
            const Result r = receive(make(path(id, rate, snr, 3), 6), rate, id);
            printf("path at %.0f dB: %d pictures, %d whole, %.3f %% wrong, MER %.1f dB\n", snr, r.pictures, r.whole, 100 * r.share(), r.t.merDb);
        }
    }
}

// Another pilot 37 MHz away, 20 dB stronger, in one wide capture
static void neighbour() {
    const double rate = 61.44e6;
    GenConfig g;
    g.rateHz = rate; g.snrDb = 25;
    std::vector<cf32> x = make(g, 4);
    g.snrDb = 100; g.seed = 77;
    const std::vector<cf32> y = make(g, 4);
    for (size_t i = 0; i < std::min(x.size(), y.size()); i++) {
        const double a = 2 * math::kPi * std::fmod(37e6 / rate * (double)i, 1.0);
        x[i] += y[i] * cf32((float)(10 * std::cos(a)), (float)(10 * std::sin(a)));
    }
    const Result r = receive(x, rate, ModeId::P720x60);
    printf("neighbour 20 dB stronger: %d pictures, %d whole, %.3f %% wrong, MER %.1f dB\n", r.pictures, r.whole, 100 * r.share(), r.t.merDb);
    CHECK(r.pictures >= 2 && r.whole == r.pictures && r.t.merDb > 13, "neighbour: %d pictures, %d whole, MER %.1f dB", r.pictures, r.whole, r.t.merDb);
}

// Samples lost in the middle: as zeros (what the drivers pass on) and simply missing, which leaves no trace of how many they were beyond the pilot phase
static void gaps() {
    const double rate = 30e6;
    for (double ms : {1.0, 30.0}) for (bool zeros : {true, false}) for (double at : {0.0531, 0.0604, 0.0665}) {
        GenConfig g;
        g.rateHz = rate; g.snrDb = 30; g.clockPpm = 10; g.offsetHz = -20e3;
        std::vector<cf32> x = make(g, 11);
        const size_t a = (size_t)(at * rate), n = (size_t)(ms * 1e-3 * rate);
        if (zeros) std::fill(x.begin() + (ptrdiff_t)a, x.begin() + (ptrdiff_t)(a + n), cf32(0, 0));
        else x.erase(x.begin() + (ptrdiff_t)a, x.begin() + (ptrdiff_t)(a + n));
        const double end = zeros ? at + ms * 1e-3 : at;
        const Result r = receive(x, rate, ModeId::P720x60, nullptr, end);
        printf("%2.0f ms %s at %.1f ms: whole again after %.1f ms, %d pictures, %d whole, %llu wrong cells\n", ms, zeros ? "of zeros" : "missing ", at * 1e3, r.backAt * 1e3, r.pictures, r.whole, (unsigned long long)r.wrong);
        CHECK(r.t.state == State::Locked && r.backAt > 0 && r.backAt < 0.06, "%.0f ms, zeros %d: whole again after %.1f ms", ms, zeros, r.backAt * 1e3);
        CHECK(r.wrongWhole == 0 && r.whole < 10 && r.t.lostSymbols > (zeros ? 20u : 2u), "%.0f ms, zeros %d: %d pictures passed on wrong, %d whole", ms, zeros, r.wrongWhole, r.whole);
        if (zeros) CHECK(r.wrong == 0, "%.0f ms: %llu cells in the wrong place", ms, (unsigned long long)r.wrong);
    }
}

static void others() {
    std::mt19937 rng(5);
    dect2::normal_distribution<float> gauss(0.f, 0.7f);
    for (int kind = 0; kind < 3; kind++) {
        const double rate = kind == 2 ? 40e6 : 30e6;
        Receiver rx(rate);
        bool locked = false, wide = false;
        std::vector<cf32> x;
        Fft f(2048);
        const int frames = kind == 1 ? 40 : 100;
        size_t total = 0;
        for (int b = 0; b < frames; b++) {   // 5 s in all (2 s of the carrier)
            x.clear();
            const size_t n = (size_t)(0.05 * rate);
            if (kind == 2) {   // OFDM of 2048 carriers, 1024 of them used: 20 MHz, prefix of an eighth
                while (x.size() < n) {
                    cf32 v[2048] = {};
                    for (int k = -512; k <= 512; k++) if (k) v[k & 2047] = cf32(rng() & 1 ? 0.02f : -0.02f, rng() & 1 ? 0.02f : -0.02f);
                    f.inverse(v);
                    x.insert(x.end(), v + 2048 - 256, v + 2048);
                    x.insert(x.end(), v, v + 2048);
                }
            } else {
                x.resize(n);
                for (size_t i = 0; i < n; i++) x[i] = cf32(gauss(rng), gauss(rng));
                if (kind == 1) for (size_t i = 0; i < n; i++) x[i] = 0.05f * x[i] + std::polar(1.f, (float)std::fmod(2 * math::kPi * 0.137 * (double)(total + i), 2 * math::kPi));
            }
            total += x.size();
            rx.push(x.data(), x.size());
            locked |= rx.telemetry().state == State::Locked; wide |= rx.telemetry().state == State::TooWide;
        }
        CHECK(!locked && !wide && rx.telemetry().pictures == 0, "signal %d: locked %d, too wide %d", kind, locked, wide);
    }
    // the wide mode at 20 Msps: said to be too wide, nothing decoded
    GenConfig g;
    g.rateHz = 20e6; g.snrDb = 25;
    const Result r = receive(make(g, 4), 20e6, ModeId::P720x60);
    CHECK(r.everWide && !r.everLocked && r.pictures == 0 && r.t.state == State::TooWide, "wide at 20 Msps: too wide %d, locked %d", r.everWide, r.everLocked);
}

static void cost() {
    for (const ModeId id : {ModeId::P720x60, ModeId::P540x60}) {
        const bool narrow = id == ModeId::P540x60;
        const double rate = narrow ? 20e6 : 30e6;
        const std::vector<cf32> x = make(path(id, rate, 25, 1), 12);
        double best = 1e9;
        for (int i = 0; i < 5; i++) {
            Receiver rx(rate);
            const double t0 = threadCpuSecs();
            rx.push(x.data(), x.size());
            best = std::min(best, threadCpuSecs() - t0);
        }
        const double secs = (double)x.size() / rate;
        printf("cost, %s at %.0f Msps: %.1f %% of a core\n", modeOf(id)->name, rate / 1e6, 100 * best / secs);
        prof::stageProfEnable(true);
        const auto before = prof::stageProfSnapshot();
        { Receiver rx(rate); rx.push(x.data(), x.size()); }
        prof::stageProfEnable(false);
        for (const auto& s : prof::stageProfSnapshot()) {
            double was = 0;
            for (const auto& b : before) if (b.first == s.first) was = b.second.first;
            if (s.first.rfind("hdzero", 0) == 0) printf("  %s %.1f %%\n", s.first.c_str(), 100 * (s.second.first - was) / secs);
        }
    }
}

int main(int argc, char** argv) {
    const std::string only = argc > 1 ? argv[1] : "";
    if (only.empty() || only == "clean") clean();
    if (only.empty() || only == "path") impaired();
    if (only.empty() || only == "neighbour") neighbour();
    if (only.empty() || only == "gaps") gaps();
    if (only.empty() || only == "others") others();
    if (only == "cost") cost();
    return testSummary("hdzero rx");
}
