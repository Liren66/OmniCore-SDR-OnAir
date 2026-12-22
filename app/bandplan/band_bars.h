// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #969: the band plan as bars over the spectrum and the waterfall. Every band of the active plan is a bar from its start to its end, in the
// colour the plan file gives it ("color": "#rrggbb") or else the colour of its service, so all TV bands share one colour, all amateur bands
// another, and so on. Pure logic, no ImGui: which bars are in view, in which order they are drawn (wide first, so a narrow band inside a wide
// one stays visible on top), and which band is under the mouse (the narrowest that holds the frequency). tests/app/test_band_bars.cpp.
#pragma once
#include <algorithm>
#include <string>
#include <vector>

namespace bandbars {

struct Src {
    double loHz = 0, hiHz = 0;
    std::string name, service, note;
    unsigned rgb = 0;     // 0xRRGGBB
    bool ownColour = false;   // rgb came from the plan file
};

struct Bar { double loMhz = 0, hiMhz = 0; int src = -1; unsigned rgb = 0; };

// One colour per service of the plan format (docs/band-plans.md), far enough apart to tell the services from each other on a dark strip.
inline unsigned serviceColour(const std::string& service) {
    if (service == "tv") return 0x8a5cc2;      // violet
    if (service == "fm") return 0xd2643c;      // orange red
    if (service == "dab") return 0xc8a03a;     // ochre
    if (service == "am") return 0xb07850;      // brown
    if (service == "air") return 0x3c8cd2;     // sky blue
    if (service == "pmr") return 0xc85a96;     // pink
    if (service == "marine") return 0x2aa5a0;  // teal
    if (service == "ham") return 0x4caf50;     // green
    if (service == "ism") return 0xb4b43c;     // olive yellow
    return 0x707884;                           // other: grey
}

// The colour a band is drawn in: its own from the file, else its service's.
inline unsigned colourOf(const Src& s) { return s.ownColour ? s.rgb : serviceColour(s.service); }

// The bars in view [loMhz, hiMhz], clipped to it, in drawing order: the widest band first, so narrower ones are drawn over it.
inline std::vector<Bar> inView(const std::vector<Src>& src, double loMhz, double hiMhz) {
    std::vector<Bar> out;
    if (!(hiMhz > loMhz)) return out;
    for (int i = 0; i < (int)src.size(); i++) {
        const double a = src[i].loHz / 1e6, b = src[i].hiHz / 1e6;
        if (!(b > a) || b < loMhz || a > hiMhz) continue;
        out.push_back({std::max(a, loMhz), std::min(b, hiMhz), i, colourOf(src[i])});
    }
    std::stable_sort(out.begin(), out.end(), [&](const Bar& x, const Bar& y) {
        return src[x.src].hiHz - src[x.src].loHz > src[y.src].hiHz - src[y.src].loHz;
    });
    return out;
}

// The band under a frequency: the narrowest one that holds it (the one drawn on top), or -1.
inline int at(const std::vector<Src>& src, double mhz) {
    const double hz = mhz * 1e6;
    int best = -1;
    for (int i = 0; i < (int)src.size(); i++) {
        if (hz < src[i].loHz || hz > src[i].hiHz || !(src[i].hiHz > src[i].loHz)) continue;
        if (best < 0 || src[i].hiHz - src[i].loHz < src[best].hiHz - src[best].loHz) best = i;
    }
    return best;
}

}  // namespace bandbars
