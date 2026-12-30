// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #1119: a message under the ADC meter came and went, and the controls below it moved away from the pointer. Its place keeps one height
// (app/ui/steady_text.h), a long message scrolls inside it, and the meter strip of the side panel uses it.
#include "../../app/ui/steady_text.h"
#include "imgui_internal.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

struct Seen { float below = 0, scroll = 0; };
static Seen frame(float width, const char* text) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1000, 600);
    io.DeltaTime = 1.f / 60.f;
    Seen r;
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(width, 500));
    ImGui::Begin("##panel", nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDecoration);
    ImGui::TextUnformatted("ADC");
    steadyText("##note", 2, ImVec4(1, 1, 1, 1), text);
    ImGui::Button("Below");
    r.below = ImGui::GetItemRectMin().y;
    ImGui::End();
    ImGui::Render();
    for (ImGuiWindow* w : ImGui::GetCurrentContext()->Windows) if (std::string(w->Name).find("##note") != std::string::npos) r.scroll = w->ScrollMax.y;   // how far the text can scroll
    return r;
}

int main() {
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    unsigned char* px; int w, h;
    ImGui::GetIO().Fonts->GetTexDataAsRGBA32(&px, &w, &h);
    const std::string longText = "(!) Weak signal: " + std::string("more gain does not help here, a better antenna or a preamplifier at the antenna does; ") + "the noise of the radio itself is far below the noise of the band";
    for (float width : {160.f, 260.f, 420.f, 900.f}) {
        Seen none, brief, full;
        for (int i = 0; i < 4; i++) none = frame(width, "");
        for (int i = 0; i < 4; i++) brief = frame(width, "(!) Weak signal");
        for (int i = 0; i < 4; i++) full = frame(width, longText.c_str());
        check(none.below == brief.below && none.below == full.below, "the control below the message moved");
        check(brief.scroll == 0, "a short message scrolls");
        if (width < 300) check(full.scroll > 0, "a long message in a narrow panel cannot be read to its end");
    }
    ImGui::DestroyContext();

    std::ifstream f(DECT2_SOURCE_DIR "/app/panels/autogain_ui.cpp");
    std::stringstream s;
    s << f.rdbuf();
    check(s.str().find("steadyText(\"##agadvice\"") != std::string::npos, "the ADC meter strip of the side panel does not keep the place of its message");
    printf(fails ? "steady text: %d failed\n" : "steady text: all passed\n", fails);
    return fails != 0;
}
