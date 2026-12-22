// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #853: the FM radio panel's controls must not move while RDS comes and goes. A source check: "Type and flags" is always there, and the rows
// that exist only with data come after the last control (Warm; the volume is in the top bar).
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

int main() {
    std::ifstream f(DECT2_SOURCE_DIR "/app/fm/fm_ui.cpp", std::ios::binary);
    std::stringstream ss; ss << f.rdbuf();
    const std::string src = ss.str();
    const size_t panel = src.find("void fmRadioPanel("), last = src.find("\"##fmwarm\"", panel);
    check(panel != std::string::npos && last != std::string::npos, "the panel and its last control found");
    for (const char* r : {"tr(\"Now playing\")", "tr(\"Text (eRT)\")", "tr(\"Call letters\")", "tr(\"Subcarriers\")", "tr(\"RDS2 text\")", "tr(\"Listen to\")", "tr(\"Multipath\")"}) {
        const size_t at = src.find(r, panel);
        if (at == std::string::npos || at < last) { printf("above the controls: %s\n", r); fails++; }
    }
    check(src.find("row(Ic::Layers, \"Type and flags\", \"%s\", fl);", panel) < last, "Type and flags is one unconditional row showing \"-\" without data");
    if (!fails) printf("fm_panel_rows: all passed\n");
    return fails ? 1 : 0;
}
