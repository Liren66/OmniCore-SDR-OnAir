// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each radio keeps its own gain (#1051): switching radios brings back the gain, stages, amp and Auto choice each one had; a gain set together
// with the radio is kept; a recording or the test signal in between changes nothing.
#include "state/radio_gain.h"
#include <cstdio>
#include <map>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
using namespace radiogain;

int main() {
    std::map<std::string, std::string> store;
    const auto load = [&](const std::string& k) { const auto i = store.find(k); return i == store.end() ? std::string() : i->second; };
    const auto save = [&](const std::string& k, const std::string& v) { store[k] = v; };
    Tracker t;
    const auto at = [&](const char* key, Gains& g) { return follow(t, key, g, load, save); };

    Gains g{16, 20, 30, false, false};
    CHECK(!at("hackrf", g) && g.lna == 16 && g.gain == 30);   // nothing saved: the gain stays
    g.lna = 24; g.vga = 30; g.amp = true; at("hackrf", g);    // set by the user, seen in the next frame
    CHECK(!at("msi", g) && g.lna == 24);                      // a radio without a saved gain: the program's own start gain decides
    g.gain = 45.5; g.agc = true; g.amp = false; g.lna = 8; at("msi", g);
    CHECK(at("hackrf", g) && g.lna == 24 && g.vga == 30 && g.amp && g.gain == 30 && !g.agc);
    CHECK(at("msi", g) && g.gain == 45.5 && g.agc && g.lna == 8 && !g.amp);
    CHECK(!at("", g) && g.gain == 45.5);                      // a recording in between
    CHECK(!at("msi", g) && g.gain == 45.5 && g.agc);
    // a workspace sets the radio and the stages: they stay, the rest is the radio's own
    g.lna = 40; g.vga = 2;
    CHECK(at("hackrf", g) && g.lna == 40 && g.vga == 2 && g.gain == 30 && !g.agc);
    // a stored frequency sets the radio and the overall gain
    g.gain = 12;
    CHECK(!at("msi", g) && g.gain == 12 && g.agc);

    Gains b;
    CHECK(decode(encode({-3, 7, -31.5, true, false}), b) && b.lna == -3 && b.vga == 7 && b.gain == -31.5 && b.amp && !b.agc);
    CHECK(!decode("", b) && !decode("1;2", b));
    printf(fails ? "radio_gain: %d FAILED\n" : "radio_gain: all passed\n", fails);
    return fails ? 1 : 0;
}
