// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Remote Desktop disconnect (#783): the disconnect event closes the drawing gate at once even while the last probe still says the
// desktop is open (the old 4-a-second poll let frames through and the Intel GL driver crashed); it reopens only after the display settled.
#include "../../app/platform/session_gate.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using sessgate::Event;
    sessgate::Gate g;
    CHECK(!g.away(0), "a fresh session draws");
    g.probe(true, 1);
    g.event(Event::Away, 10);
    CHECK(g.away(10.0), "disconnect closes the gate at once, before any probe notices");
    g.probe(true, 10.1);
    CHECK(g.away(10.1), "a stale 'desktop open' probe does not reopen it");
    CHECK(g.away(100), "still closed long after");
    g.event(Event::Back, 200);
    CHECK(g.away(200.5), "reconnect: waits for the display to settle");
    CHECK(!g.away(200 + sessgate::Gate::kSettle + 0.01), "then draws again");

    sessgate::Gate p;   // the probe alone (a lock without the event)
    p.probe(false, 5);
    CHECK(p.away(5) && p.away(50), "probe says gone: closed");
    p.probe(true, 60);
    CHECK(p.away(60.5) && !p.away(60 + sessgate::Gate::kSettle + 0.01), "probe says back: settle, then open");

    sessgate::Gate d;   // a display mode change (the RDP display driver swapped in)
    d.event(Event::DisplayChange, 30);
    CHECK(d.away(30.5) && !d.away(32), "display change holds drawing briefly");
    d.event(Event::Back, 40);   // Back without a prior Away changes nothing
    CHECK(!d.away(40), "Back alone does not close the gate");

    sessgate::Gate r;   // a reconnect: the graphics context is looked after once; a lock leaves it alone
    r.event(Event::Away, 1); r.event(Event::Back, 2);
    CHECK(!r.moved(), "lock and unlock keep the display");
    r.event(Event::Disconnect, 10);
    CHECK(r.away(10) && r.moved(), "a disconnect closes the gate and marks the display as gone");
    r.event(Event::Connect, 20);
    CHECK(r.away(20.5) && !r.away(20 + sessgate::Gate::kSettle + 0.01) && r.moved(), "a reconnect settles like an unlock; the mark stays");
    r.settled();
    CHECK(!r.moved(), "until the graphics layer has dealt with it");
    r.unsettled();
    CHECK(r.moved(), "no working context yet: nothing may be drawn, the graphics layer tries again");
    r.settled();
    CHECK(!r.moved(), "drawn again once it has one");
    r.event(Event::Connect, 40);   // the session taken over by another computer without a disconnect seen
    CHECK(r.moved() && !r.away(40), "a connect alone marks it too");

    if (failures) { std::printf("%d failure(s)\n", failures); return 1; }
    std::printf("session gate: OK\n");
    return 0;
}
