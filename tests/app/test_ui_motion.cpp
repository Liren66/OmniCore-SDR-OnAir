// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The interface's movement on real Dear ImGui controls (app/ui/kit/anim.cpp and its hooks in third_party/imgui), without a window: every
// movement a mouse starts comes to an end (or the frame loop would draw 60 frames a second for ever), what is at rest looks exactly as it does
// with no movement at all, and with Reduce motion nothing is ever on its way.
#include "../../app/ui/kit/anim.h"
#include "imgui.h"
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

struct Ui {
    bool check = false, sw = false;
    int tab = 0, combo = 0;
    float slider = 3;
    ImVec2 at[8];   // the middle of: button, checkbox, tab 0, tab 1, header, combo, row, slider
};

static void place(ImVec2& p) { const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax(); p = ImVec2(std::floor((a.x + b.x) * 0.5f), std::floor((a.y + b.y) * 0.5f)); }

static void draw(Ui& u) {
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(600, 500));
    ImGui::Begin("w", nullptr, ImGuiWindowFlags_NoDecoration);
    ImGui::Button("Button"); place(u.at[0]);
    ImGui::Checkbox("Check", &u.check); place(u.at[1]);
    if (ImGui::BeginTabBar("tabs", ImGuiTabBarFlags_DrawSelectedOverline)) {
        for (int i = 0; i < 3; i++) {
            const char* n[3] = {"One", "The second", "3"};
            const bool open = ImGui::BeginTabItem(n[i]);
            if (i < 2) place(u.at[2 + i]);
            if (open) { ImGui::Text("tab %d", i); ImGui::EndTabItem(); }
        }
        ImGui::EndTabBar();
    }
    const bool open = ImGui::CollapsingHeader("Header"); place(u.at[4]);
    if (open) ImGui::TextUnformatted("inside");
    const char* items[3] = {"a", "b", "c"};
    ImGui::Combo("Combo", &u.combo, items, 3); place(u.at[5]);
    ImGui::Selectable("Row", false); place(u.at[6]);
    ImGui::SliderFloat("Slider", &u.slider, 0, 10); place(u.at[7]);
    const ImGuiID id = ImGui::GetID("own");
    const ImVec4 c = anim::colour(id, u.check ? ImVec4(1, 0, 0, 1) : ImVec4(0, 0, 1, 1));
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(p.x + 10 + anim::slide(id, u.check ? 90.f : 0.f) + 20 * anim::state(id, u.check), p.y + 10), ImGui::GetColorU32(c));
    ImGui::End();
}

static void frame(Ui& u, float dt = 1.f / 60) {
    for (ImTextureData* t : ImGui::GetPlatformIO().Textures)
        if (t->Status != ImTextureStatus_OK && t->Status != ImTextureStatus_Destroyed) { t->SetTexID((ImTextureID)1); t->SetStatus(ImTextureStatus_OK); }
    ImGui::GetIO().DeltaTime = dt;
    ImGui::NewFrame();
    anim::frameBegin();
    draw(u);
    ImGui::Render();
    anim::afterRender(ImGui::GetDrawData());
}

static std::vector<float> picture() {   // every corner drawn, with its colour
    std::vector<float> v;
    const ImDrawData* d = ImGui::GetDrawData();
    for (int i = 0; i < d->CmdListsCount; i++) for (const ImDrawVert& q : d->CmdLists[i]->VtxBuffer) { v.push_back(q.pos.x); v.push_back(q.pos.y); v.push_back((float)(q.col & 0xFFFFFF)); v.push_back((float)(q.col >> 24)); }
    return v;
}

// frames until nothing moves any more; -1: it never ends
static int settle(Ui& u) { for (int i = 0; i < 240; i++) { frame(u); if (!anim::busy()) return i; } return -1; }

static void click(Ui& u, ImVec2 p) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(p.x, p.y); frame(u); frame(u);
    io.AddMouseButtonEvent(0, true); frame(u);
    io.AddMouseButtonEvent(0, false); frame(u);
}

int main() {
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(600, 500);
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures | ImGuiBackendFlags_RendererHasVtxOffset;
    Ui u;
    for (int i = 0; i < 40; i++) frame(u);
    CHECK(!anim::busy(), "nothing touched, nothing moves");
    const char* name[8] = {"button", "checkbox", "first tab", "second tab", "header", "combo", "row", "slider"};

    // each control: the mouse comes, clicks, goes; it moves on the way and ends, and the end is the picture without any movement
    for (int k : {0, 1, 3, 2, 4, 5, 6, 7, 1, 4}) {
        const ImVec2 at = u.at[k];
        io.AddMousePosEvent(at.x, at.y);
        frame(u); frame(u);
        CHECK(anim::busy(), "%s: the mouse over it moves something", name[k]);
        const int in = settle(u);
        CHECK(in >= 0 && in < 30, "%s: it settles under the mouse: %d frames", name[k], in);
        click(u, at);
        CHECK(settle(u) >= 0, "%s: it settles after a click", name[k]);
        if (k == 5) click(u, ImVec2(590, 490));   // beside it: the list closes
        io.AddMousePosEvent(590, 490);
        frame(u);
        const int out = settle(u);
        CHECK(out >= 0 && out < 60, "%s: it settles when the mouse has gone: %d frames", name[k], out);
        frame(u);
        const std::vector<float> moved = picture();
        anim::setStill(true); frame(u); frame(u);
        CHECK(picture() == moved, "%s: at rest it looks as it does with no movement", name[k]);
        anim::setStill(false); frame(u); frame(u);
        CHECK(!anim::busy(), "%s: and movement switched on again starts nothing", name[k]);
    }
    // it does move: the frame after a click is neither the start nor the end
    frame(u);
    const std::vector<float> before = picture();
    click(u, u.at[1]);
    const std::vector<float> during = picture();
    settle(u);
    CHECK(during != before && during != picture(), "a click is seen on its way");
    // a control that leaves the screen half way through is forgotten
    io.AddMousePosEvent(u.at[0].x, u.at[0].y); frame(u); frame(u);
    for (int i = 0; i < 4; i++) {
        ImGui::GetIO().DeltaTime = 1.f / 60; ImGui::NewFrame(); anim::frameBegin(); ImGui::Render(); anim::afterRender(ImGui::GetDrawData());
    }
    CHECK(!anim::busy(), "nothing on the screen, nothing moves");
    // left alone for a long time nothing ever moves again: the clean-up every 600 frames once forgot the windows on the screen, and all of
    // them faded in anew, a blink of the whole interface every ten seconds (5.6)
    {
        settle(u); frame(u);
        const std::vector<float> still = picture();
        int blinks = 0;
        for (int i = 0; i < 2500; i++) { frame(u); if (anim::busy() || picture() != still) blinks++; }
        CHECK(blinks == 0, "the interface left alone: %d of 2500 frames moved", blinks);
    }
    // a window of its own (app/ui/own_window.cpp) has its own context, opened long after the app started: its frame count is far behind
    {
        ImGuiContext* main = ImGui::GetCurrentContext();
        for (int i = 0; i < 700; i++) frame(u);
        ImGuiContext* own = ImGui::CreateContext(io.Fonts);
        ImGui::SetCurrentContext(own);
        ImGuiIO& o = ImGui::GetIO();
        o.IniFilename = nullptr; o.DisplaySize = ImVec2(600, 500);
        o.BackendFlags |= ImGuiBackendFlags_RendererHasTextures | ImGuiBackendFlags_RendererHasVtxOffset;
        Ui w;
        auto both = [&] {   // as the app's loop: the main window's frame, then the other's
            ImGui::SetCurrentContext(main); ImGui::NewFrame(); anim::frameBegin();
            ImGui::SetCurrentContext(own); o.DeltaTime = 1.f / 60; ImGui::NewFrame(); draw(w); ImGui::Render();
            ImGui::SetCurrentContext(main); ImGui::Render(); anim::afterRender(ImGui::GetDrawData());
            ImGui::SetCurrentContext(own);
        };
        for (int i = 0; i < 5; i++) both();
        o.AddMousePosEvent(w.at[0].x, w.at[0].y);
        for (int i = 0; i < 40; i++) both();
        CHECK(!anim::busy(), "a window of its own: the hover comes to an end");
        ImGui::DestroyContext(own);
        ImGui::SetCurrentContext(main);
    }
    // a section whose open state is kept by the app (the General receiver's sidebar): a click folds it, a click opens it. The state was once
    // read from "is the body drawn", which stays true while it slides shut, so the section could never be folded (5.5, #1044)
    for (const bool reduced : {false, true}) {
        anim::setReduced(reduced);
        bool kept = true, body = false;
        ImVec2 head;
        auto step = [&] {
            io.DeltaTime = 1.f / 60; ImGui::NewFrame(); anim::frameBegin();
            ImGui::SetNextWindowPos(ImVec2(0, 0)); ImGui::SetNextWindowSize(ImVec2(300, 300));
            ImGui::Begin("kept", nullptr, ImGuiWindowFlags_NoDecoration);
            body = anim::keptSection(kept, [&] {
                anim::sectionGap();
                const bool open = ImGui::CollapsingHeader("Status");
                place(head);
                return anim::sectionOpen(ImGui::GetItemID(), open);
            });
            if (body) for (int i = 0; i < 4; i++) ImGui::TextUnformatted("inside");
            ImGui::End();
            ImGui::Render(); anim::afterRender(ImGui::GetDrawData());
        };
        auto press = [&] {
            io.AddMousePosEvent(head.x, head.y); step(); step();
            io.AddMouseButtonEvent(0, true); step();
            io.AddMouseButtonEvent(0, false); step();
        };
        for (int i = 0; i < 5; i++) step();
        for (int round = 0; round < 2; round++) {
            press();
            CHECK(!kept, "kept section, reduced %d: a click folds it", (int)reduced);
            CHECK(body == !reduced, "kept section, reduced %d: its body slides shut", (int)reduced);
            for (int i = 0; i < 40; i++) step();
            CHECK(!kept && !body, "kept section, reduced %d: and it stays folded", (int)reduced);
            press();
            for (int i = 0; i < 40; i++) step();
            CHECK(kept && body, "kept section, reduced %d: another click opens it", (int)reduced);
        }
    }
    // Reduce motion
    anim::setReduced(true);
    frame(u);
    for (int k = 0; k < 8; k++) { click(u, u.at[k]); CHECK(!anim::busy(), "%s: Reduce motion moves nothing", name[k]); if (k == 5) click(u, ImVec2(590, 490)); }
    anim::shutdown();
    ImGui::DestroyContext();
    std::printf(failures ? "ui motion: %d failure(s)\n" : "ui motion: ok\n", failures);
    return failures ? 1 : 0;
}
