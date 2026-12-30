// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The even motion of the waterfall and the trace (app/gfx/wf_scroll.h): rows that come unevenly (+-40 % of a row around their time, or two
// at a time) give even steps at 60 frames a second, never backwards, never past the place of the next row, with no drift.
#include "../../app/gfx/wf_scroll.h"
#include <cstdio>
#include <functional>
#include <random>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

struct Result { double worst = 0, minStep = 1e9, maxFrac = -1e9, minFrac = 1e9, lagFirst = 0, lagLast = 0; };

// rows due every trueDt seconds, given to the clock with rowDt (what Waterfall measured); at(i): how late row i is, in rows
static Result run(double trueDt, double rowDt, const std::function<double(int)>& at, bool old) {
    wfscroll::Clock c;
    Result r;
    const double frame = 1.0 / 60, even = frame / trueDt, settle = 40, end = 640;
    long long rows = 0;
    double pushT = 0, prev = 0;
    double sum = 0; int n = 0;
    for (int f = 1; f * frame < end; f++) {
        const double now = f * frame;
        while ((rows + 1 + at((int)rows + 1)) * trueDt <= now) { rows++; pushT = now; }
        const double fr = old ? wfscroll::sinceRow(now, pushT, rowDt) : c.frac(now, rows, (int)std::min(512LL, rows), rowDt, pushT);
        const double pos = (double)rows + fr;
        if (now > settle) {
            r.worst = std::max(r.worst, std::fabs((pos - prev) / even - 1));
            r.minStep = std::min(r.minStep, pos - prev);
            r.maxFrac = std::max(r.maxFrac, fr); r.minFrac = std::min(r.minFrac, fr);
            sum += now / trueDt - pos; n++;
            if (n % 3000 == 0) { r.lagLast = sum / 3000; sum = 0; if (n == 3000) r.lagFirst = r.lagLast; }   // the mean of 50 s
        }
        prev = pos;
    }
    return r;
}

int main() {
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> u(-0.4, 0.4);
    std::vector<double> jit(40000);
    for (double& j : jit) j = u(rng);
    struct Case { const char* name; double trueDt, rowDt; std::function<double(int)> late; };
    const Case cases[] = {
        {"even rows", 1.0 / 30, 1.0 / 30, [](int) { return 0.0; }},
        {"+-40 % jitter", 1.0 / 30, 1.0 / 30, [&](int i) { return jit[(size_t)i]; }},
        {"always two at a time", 1.0 / 30, 1.0 / 30, [](int i) { return i % 2 ? 1.0 : 0.0; }},
        {"jitter and some bursts of two", 1.0 / 30, 1.0 / 30, [&](int i) { return i % 14 == 5 ? 1.0 + jit[(size_t)i + 1] : jit[(size_t)i]; }},
        {"jitter, row time 2 % too long", 1.0 / 30, 1.02 / 30, [&](int i) { return jit[(size_t)i]; }},
        {"jitter, 24.7 rows a second", 1.0 / 24.7, 1.0 / 25, [&](int i) { return jit[(size_t)i]; }},
    };
    std::printf("%-32s %18s %18s %14s\n", "rows", "worst step, before", "worst step, now", "frac now");
    for (const Case& k : cases) {
        const Result o = run(k.trueDt, k.rowDt, k.late, true), r = run(k.trueDt, k.rowDt, k.late, false);
        std::printf("%-32s %16.1f %% %16.1f %% %6.2f..%.2f\n", k.name, 100 * o.worst, 100 * r.worst, r.minFrac, r.maxFrac);
        CHECK(r.worst <= 0.15, "%s: a step is %.1f %% off even", k.name, 100 * r.worst);
        CHECK(r.minStep >= 0, "%s: moved backwards by %.3f rows", k.name, -r.minStep);
        CHECK(r.maxFrac <= 1 + 1e-9, "%s: %.3f rows past the newest", k.name, r.maxFrac);
        CHECK(r.minFrac >= -3, "%s: %.3f rows behind the newest", k.name, -r.minFrac);
        CHECK(std::fabs(r.lagLast - r.lagFirst) < 0.25, "%s: drifted %.3f rows in ten minutes", k.name, r.lagLast - r.lagFirst);
    }
    {   // the rows stop for two seconds: the picture waits at the place of the next row, then goes straight to the new one
        wfscroll::Clock c;
        double now = 0, prev = 0, pushT = 0; long long rows = 0;
        auto frame = [&](bool row) { now += 1.0 / 60; if (row) { rows++; pushT = now; } const double p = (double)rows + c.frac(now, rows, 100, 1.0 / 30, pushT); const double d = p - prev; prev = p; return d; };
        for (int i = 0; i < 600; i++) frame(i % 2 == 0);
        double back = 0;
        for (int i = 0; i < 120; i++) back = std::min(back, frame(false));
        CHECK(std::fabs(prev - (double)(rows + 1)) < 1e-9, "stalled: waits at the next row's place, not at %.3f", prev - (double)rows);
        rows += 5; back = std::min(back, frame(true));   // six rows at once
        CHECK(std::fabs(prev - ((double)rows - c.lag)) < 1e-6, "after a stall: at the new row at once, not %.3f rows from it", prev - (double)rows);
        for (int i = 0; i < 60; i++) back = std::min(back, frame(i % 2 == 1));
        CHECK(back >= 0, "never backwards around a stall (%.3f)", back);
        const double lim = (double)rows + c.frac(now, rows, 0, 1.0 / 30, pushT);   // the history was started again (a new sample rate)
        CHECK(std::fabs(lim - ((double)rows - 0.5)) < 1e-9, "a reset history snaps");
        c.frac(now + 1, rows + 3, 100, 1.0 / 30, now + 1);   // not drawn for a second
        CHECK(std::fabs(c.pos - ((double)rows + 2.5)) < 1e-9, "a plot shown again snaps");
        CHECK(std::fabs(c.frac(now + 1.25, rows + 3, 100, 0.5, now + 1) - 0.5) < 1e-9, "slow rows: measured from the newest row, as before");
    }
    {   // the trace: from one spectrum to the next in even steps, the real points kept, snap on another view or after a pause
        wfscroll::TraceBlend b;
        wfscroll::TraceBlend::Key k{}, k2{}; k2[3] = 1;
        const std::vector<double> x{0, 1}, a{-100, -80}, z{-90, -60};
        b.take(x, a, k, 1, 10.0);
        CHECK(b.shown(10.0) == a, "the first spectrum is shown at once");
        CHECK(b.holds(k, 1) && !b.holds(k, 2) && !b.holds(k2, 1), "a new spectrum or view needs new points");
        b.take(x, z, k, 2, 10.0 + 1.0 / 30);
        CHECK(std::fabs(b.shown(10.0 + 1.0 / 30)[1] + 80) < 1e-9, "a new spectrum does not jump");
        CHECK(std::fabs(b.shown(10.0 + 1.5 / 30)[1] + 70) < 1e-6, "half way after half the time");
        CHECK(b.to == z, "the real points are kept for the readouts");
        CHECK(b.shown(10.0 + 2.01 / 30) == z, "there when the next one is due");
        b.take(x, a, k2, 3, 10.0 + 2.0 / 30);
        CHECK(b.shown(10.0 + 2.0 / 30) == a, "another view snaps");
        b.take(x, z, k2, 4, 11.0);
        CHECK(b.shown(11.0) == z, "a pause snaps");
    }
    std::printf(failures ? "waterfall scroll: %d failure(s)\n" : "waterfall scroll: ok\n", failures);
    return failures ? 1 : 0;
}
