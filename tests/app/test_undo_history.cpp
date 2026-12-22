// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #1000: undo and redo of the frequency, the mode and the settings (app/state/undo_history.h): a settled change is one step, a drag is one step,
// a change taken back before it settles is none, several levels each way, a new change drops the redo steps, a change still settling is undone
// first, what the app settles to after an undo is not a new step, and the history keeps at most `cap` steps. The Undo and Redo keys are
// Ctrl+Z and Ctrl+Shift+Z (or Ctrl+Y) by default and clash with no other default (app/ui/input_map.h).
#include "../../app/state/undo_history.h"
#include "../../app/ui/input_map.h"
#include <cmath>
#include <cstdio>

using undohist::History;
using undohist::State;

static int gFail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); gFail++; } } while (0)

static State S(int fam, double mhz, const char* bw = "8") { State s; s.family = fam; s.freqMhz = mhz; s.settings["bw"] = bw; return s; }
static bool same(const State& a, const State& b) { return undohist::diff(a, b) == undohist::None; }
// the app's snapshots: one every 0.25 s for `secs` seconds, all of state s
static void hold(History& h, const State& s, double& now, double secs) { const double end = now + secs; while (now < end) { now += 0.25; h.observe(s, now); } }

int main() {
    {   // what counts as a change
        CHECK(undohist::diff(S(5, 100), S(5, 100.0000005)) == undohist::None);   // under 1 Hz
        CHECK(undohist::diff(S(5, 100), S(5, 100.001)) == undohist::Freq);
        CHECK(undohist::diff(S(5, 100), S(55, 100)) == undohist::Mode);
        CHECK(undohist::diff(S(5, 100), S(5, 100, "6")) == undohist::Settings);
        State a = S(5, 100), b = S(5, 100); b.sub = 3;
        CHECK(undohist::diff(a, b) == undohist::Mode);
        const auto k = undohist::changedKeys(S(5, 100, "8"), S(5, 100, "6"));
        CHECK(k.size() == 1 && k[0] == "bw");
    }
    {   // nothing yet: no undo, no redo
        History h; double now = 0;
        State out;
        CHECK(!h.undo(S(5, 100), now, out) && !h.redo(S(5, 100), now, out));
        h.observe(S(5, 100), now);
        CHECK(!h.canUndo(S(5, 100)) && !h.canRedo(S(5, 100)));
        hold(h, S(5, 100), now, 3);
        CHECK(h.undoSteps() == 0);
    }
    {   // several levels: frequency, then mode, then a setting; undo walks back through each, redo forward again
        History h; double now = 0;
        h.observe(S(5, 100), now);
        hold(h, S(5, 101), now, 2);
        hold(h, S(55, 101), now, 2);
        hold(h, S(55, 101, "6"), now, 2);
        CHECK(h.undoSteps() == 3);
        State cur = S(55, 101, "6"), out;
        CHECK(h.undo(cur, now, out) && same(out, S(55, 101)));
        cur = out; hold(h, cur, now, 2);   // the app applied it and settles there: no new step
        CHECK(h.undoSteps() == 2 && h.redoSteps() == 1);
        CHECK(h.undo(cur, now, out) && same(out, S(5, 101)));
        cur = out; hold(h, cur, now, 2);
        CHECK(h.undo(cur, now, out) && same(out, S(5, 100)));
        cur = out; hold(h, cur, now, 2);
        CHECK(!h.undo(cur, now, out) && !h.canUndo(cur));   // back at the start
        CHECK(h.canRedo(cur) && h.redoTarget() && same(*h.redoTarget(), S(5, 101)));
        CHECK(h.redo(cur, now, out) && same(out, S(5, 101)));
        cur = out; hold(h, cur, now, 2);
        CHECK(h.redo(cur, now, out) && same(out, S(55, 101)));
        cur = out; hold(h, cur, now, 2);
        CHECK(h.redo(cur, now, out) && same(out, S(55, 101, "6")));
        cur = out; hold(h, cur, now, 2);
        CHECK(!h.redo(cur, now, out) && h.undoSteps() == 3);
    }
    {   // a drag of the dial (a new frequency every snapshot) is one step back to where it started
        History h; double now = 0;
        h.observe(S(5, 100), now);
        for (int i = 1; i <= 20; i++) { now += 0.25; h.observe(S(5, 100 + i * 0.1), now); }
        hold(h, S(5, 102), now, 2);
        CHECK(h.undoSteps() == 1);
        State out;
        CHECK(h.undo(S(5, 102), now, out) && same(out, S(5, 100)));
    }
    {   // a change taken back before it settles is no step
        History h; double now = 0;
        h.observe(S(5, 100), now);
        now += 0.25; h.observe(S(5, 100.5), now);
        hold(h, S(5, 100), now, 2);
        CHECK(h.undoSteps() == 0 && !h.canUndo(S(5, 100)));
    }
    {   // a change still settling is the step undo takes back (the user pressed Ctrl+Z at once)
        History h; double now = 0;
        h.observe(S(5, 100), now);
        now += 0.25; h.observe(S(5, 104), now);
        CHECK(h.canUndo(S(5, 104)) && h.undoTarget() && same(*h.undoTarget(), S(5, 100)));
        State out;
        CHECK(h.undo(S(5, 104), now, out) && same(out, S(5, 100)));
        CHECK(h.redoSteps() == 1);
    }
    {   // a new change after an undo drops the redo steps
        History h; double now = 0;
        h.observe(S(5, 100), now);
        hold(h, S(5, 101), now, 2);
        State out;
        CHECK(h.undo(S(5, 101), now, out));
        hold(h, out, now, 2);
        hold(h, S(5, 99), now, 2);
        CHECK(!h.canRedo(S(5, 99)) && !h.redo(S(5, 99), now, out));
        CHECK(h.undo(S(5, 99), now, out) && same(out, S(5, 100)));
    }
    {   // a redo pressed right after a new (still settling) change does nothing and keeps that change
        History h; double now = 0;
        h.observe(S(5, 100), now);
        hold(h, S(5, 101), now, 2);
        State out;
        CHECK(h.undo(S(5, 101), now, out));
        hold(h, out, now, 2);
        now += 0.25; h.observe(S(5, 107), now);
        CHECK(!h.canRedo(S(5, 107)) && !h.redo(S(5, 107), now, out));
        CHECK(h.undo(S(5, 107), now, out) && same(out, S(5, 100)));
    }
    {   // after an undo the app settles where it settles (a mode switch moved the dial): that is the new point, not a step
        History h; double now = 0;
        h.observe(S(5, 100), now);
        hold(h, S(55, 7.1), now, 2);
        State out;
        CHECK(h.undo(S(55, 7.1), now, out) && same(out, S(5, 100)));
        now += 0.25; h.observe(S(5, 100.05), now);   // inside the quiet time
        hold(h, S(5, 100.05), now, 2);
        CHECK(h.undoSteps() == 0 && h.redoSteps() == 1 && h.canRedo(S(5, 100.05)));
    }
    {   // at most `cap` steps are kept: the oldest go
        History h; h.cap = 5; double now = 0;
        h.observe(S(5, 100), now);
        for (int i = 1; i <= 8; i++) hold(h, S(5, 100 + i), now, 2);
        CHECK(h.undoSteps() == 5);
        State cur = S(5, 108), out;
        int n = 0;
        while (h.undo(cur, now, out)) { cur = out; hold(h, cur, now, 2); n++; }
        CHECK(n == 5 && same(cur, S(5, 103)));
    }
    {   // the keys: Ctrl+Z, Ctrl+Shift+Z and Ctrl+Y (Cmd on macOS), in no clash with the other defaults
        using namespace inputmap;
        Settings d;
        CHECK(d.bind[(int)Action::Undo] == key(ImGuiKey_Z, M_Ctrl));
        CHECK(d.bind[(int)Action::Redo] == key(ImGuiKey_Z, M_Ctrl | M_Shift) && d.alt[(int)Action::Redo] == key(ImGuiKey_Y, M_Ctrl));
        CHECK((def(Action::Undo).flags & F_Cmd) && (def(Action::Redo).flags & F_Cmd) && !(def(Action::Undo).flags & F_Typing));
        CHECK(conflictsWith(d, (int)Action::Undo).empty() && conflictsWith(d, (int)Action::Redo).empty());
        CHECK(actionIndex("undo") == (int)Action::Undo && actionIndex("redo") == (int)Action::Redo);
    }
    std::printf(gFail ? "%d failure(s)\n" : "undo history: all passed\n", gFail);
    return gFail ? 1 : 0;
}
