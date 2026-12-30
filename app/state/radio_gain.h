// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Every radio keeps its own gain (#1051): the overall gain, the HackRF's stages and amp, and whether Auto gain is on are saved under the
// radio's key and come back when it is chosen again. A gain that something set together with the radio (a workspace, a stored frequency, the
// command line, the remote API) is kept: it differs from what was last seen on the radio before.
#pragma once
#include <cstdio>
#include <string>

namespace radiogain {

struct Gains {
    int lna = 0, vga = 0;
    double gain = 0;
    bool amp = false, agc = false;
    bool sameStages(const Gains& o) const { return lna == o.lna && vga == o.vga && amp == o.amp; }
};

inline std::string encode(const Gains& g) {
    char b[96];
    snprintf(b, sizeof b, "%d;%d;%d;%d;%d", g.lna, g.vga, (int)(g.gain * 10 + (g.gain < 0 ? -0.5 : 0.5)), g.amp ? 1 : 0, g.agc ? 1 : 0);   // tenths: no decimal point to depend on the locale
    return b;
}
inline bool decode(const std::string& s, Gains& g) {
    int l, v, t, a, c;
    if (sscanf(s.c_str(), "%d;%d;%d;%d;%d", &l, &v, &t, &a, &c) != 5) return false;
    g.lna = l; g.vga = v; g.gain = t / 10.0; g.amp = a != 0; g.agc = c != 0;
    return true;
}

struct Tracker {
    bool started = false;
    std::string key;   // the radio `seen` belongs to
    Gains seen;        // the gains last in use on it
};

// Called every frame and before every start with the chosen radio (key "" = a recording, the test signal, a server's radio: nothing is kept
// for it). load(key) and save(key, text) reach the settings. Returns true when the overall gain now is the one saved for this radio.
template <class Load, class Save>
bool follow(Tracker& t, const std::string& key, Gains& now, Load load, Save save) {
    if (key.empty()) return false;
    if (key == t.key) { t.seen = now; return false; }
    if (!t.key.empty()) save(t.key, encode(t.seen));
    bool mine = false;
    Gains g;
    if (decode(load(key), g)) {
        if (t.key.empty() || now.sameStages(t.seen)) { now.lna = g.lna; now.vga = g.vga; now.amp = g.amp; }
        if (t.key.empty() || now.gain == t.seen.gain) { now.gain = g.gain; mine = true; }
        if (t.key.empty() || now.agc == t.seen.agc) now.agc = g.agc;
    }
    t.key = key;
    t.seen = now;
    return mine;
}

}  // namespace radiogain
