// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The colours of the interface, as plain data. There is one look: neutral greys, flat fills without outlines (5.5), one blue for what is selected. Brightness
// (Dark, Light, High contrast) is a setting; Light turns these over in main.cpp, High contrast has its own in a11y_options.h.
// No ImGui here: tests/app/test_palette.cpp checks the text contrast.
#pragma once
#include <algorithm>
#include <cmath>

namespace uipal {

struct C { float r = 0, g = 0, b = 0; };   // sRGB 0..1
constexpr C c8(int r, int g, int b) { return C{r / 255.f, g / 255.f, b / 255.f}; }

struct Palette {
    C bg = c8(22, 22, 22);          // the window
    C rail = c8(28, 28, 28);        // panels, bars, menus
    C head = c8(40, 40, 40);        // the title bar of a panel
    C edge = c8(51, 51, 51);        // rules and separators
    C ctlEdge = c8(59, 59, 59);     // the outline of a control (High contrast and the focus ring; the flat look draws none)
    C text = c8(214, 214, 214);
    C dim = c8(160, 160, 160);      // labels, hints, units
    C bright = c8(240, 240, 240);
    C accent = c8(79, 151, 212);    // the selected thing
    C select = c8(35, 73, 107);     // the fill of a selected row, tab or button
    C frame = c8(38, 38, 38);       // inputs: with no outline the fill alone sets them off the panels (rail) and the window (bg)
    C button = c8(48, 48, 48);
    C plotBg = c8(16, 16, 16);
    C ok = c8(90, 164, 105), warn = c8(217, 164, 65), error = c8(224, 86, 76);   // status only
};

// WCAG 2.x contrast of two sRGB colours
inline float lum(const C& c) {
    auto l = [](float v) { return v <= 0.04045f ? v / 12.92f : std::pow((v + 0.055f) / 1.055f, 2.4f); };
    return 0.2126f * l(c.r) + 0.7152f * l(c.g) + 0.0722f * l(c.b);
}
inline float ratio(const C& a, const C& b) { const float x = lum(a), y = lum(b); return (std::max(x, y) + 0.05f) / (std::min(x, y) + 0.05f); }
constexpr float kTextMinRatio = 4.5f;   // WCAG AA for text, on every surface text is drawn on

// The background brightness (View > Brightness): the window's grey from 8 (near black) to 48; 22 is the original dark, kGraphite the default.
// Every surface moves with it and takes a slight cool tint above 22; a text colour that would fall under 4.5:1 on the lightest surface it is
// drawn on is lifted toward white until it passes.
constexpr int kToneMin = 8, kToneMax = 48, kToneOriginal = 22, kGraphite = 32;
inline Palette toned(int tone) {
    Palette p;
    tone = std::min(kToneMax, std::max(kToneMin, tone));
    const float d = (tone - kToneOriginal) / 255.f, tint = tone > kToneOriginal ? std::min(1.f, (tone - kToneOriginal) / 10.f) : 0.f;
    auto sh = [&](C& c) { c.r = std::min(1.f, std::max(0.f, c.r + d)); c.g = std::min(1.f, std::max(0.f, c.g + d + tint / 255.f)); c.b = std::min(1.f, std::max(0.f, c.b + d + 3 * tint / 255.f)); };
    for (C* c : {&p.bg, &p.rail, &p.head, &p.edge, &p.ctlEdge, &p.frame, &p.button, &p.plotBg}) sh(*c);
    const C surf[] = {p.bg, p.rail, p.head, p.frame, p.plotBg, p.button, p.select};
    for (C* t : {&p.text, &p.dim, &p.bright, &p.accent, &p.ok, &p.warn}) {
        const bool onAll = t == &p.text || t == &p.bright;   // control labels sit on buttons and selected rows too
        auto worst = [&] { float w = 99; for (size_t i = 0; i < (onAll ? 7u : 5u); i++) w = std::min(w, ratio(*t, surf[i])); return w; };
        for (int k = 0; k < 40 && worst() < kTextMinRatio + 0.05f; k++) { t->r += (1 - t->r) * 0.06f; t->g += (1 - t->g) * 0.06f; t->b += (1 - t->b) * 0.06f; }
    }
    return p;
}
// the palette in use: graphite until setTone picks another background
inline Palette& paletteMut() { static Palette p = toned(kGraphite); return p; }
inline const Palette& palette() { return paletteMut(); }
inline void setTone(int tone) { paletteMut() = toned(tone); }

}   // namespace uipal
