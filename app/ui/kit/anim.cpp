// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The interface's movement (anim.h). Three kinds:
// - sections: while one slides, its body is drawn in full but clipped at the height reached so far, and the next section's header is put
//   right under that height, so everything below moves with it. The end of a body is the next header at the same indent; the last section
//   of a window ends at the window's end.
// - windows: a window (a pop-up, a menu, a panel) that was not there two frames ago starts transparent and comes up to full over 140 ms; the
//   alpha of its finished vertices is scaled after ImGui::Render(). A pop-up or menu that closes leaves a copy of its last picture that
//   fades out over 120 ms (only what was drawn from the font atlas: no picture of a closed window's textures is kept).
// - values: glide() is an exponential approach per id.
#include "anim.h"
#include "anim_logic.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <unordered_map>
#include <vector>

namespace anim {
namespace {

constexpr float kSection = 0.16f, kFadeIn = 0.14f, kFadeOut = 0.12f;

bool gStill = false, gReduced = false;
bool gBusyNow = false, gBusyLast = false;

struct Glide { float v = 0; int frame = -1000; };
std::unordered_map<ImGuiID, Glide> gGlide;

struct Section { float t = 0, h = 0; int frame = -1000; };
std::unordered_map<ImGuiID, Section> gSection;
struct Pending { ImGuiID id; float startY, x, e; int clipDepth; };
std::unordered_map<ImGuiWindow*, std::vector<Pending>> gPending;   // the sections still sliding in each window, innermost last

struct Fade { double t0 = 0; int last = -1000; std::vector<ImDrawList*> keep; ImTextureData* tex = nullptr; };   // tex: the font texture the copies were drawn from
std::unordered_map<ImGuiID, Fade> gFade;
struct Ghost { std::vector<ImDrawList*> lists; std::vector<std::vector<ImU32>> cols; double t0 = 0; ImTextureData* tex = nullptr; };
std::vector<Ghost> gGhosts;

float stepDt() { return animlogic::frameDt(ImGui::GetIO().DeltaTime); }

void freeLists(std::vector<ImDrawList*>& v) { for (ImDrawList* l : v) IM_DELETE(l); v.clear(); }

// a copy of a finished list with only the commands drawn from the font atlas (text, shapes, lines)
ImDrawList* copyList(const ImDrawList* src, ImTextureData* font) {
    ImDrawList* d = IM_NEW(ImDrawList)(src->_Data);
    d->CmdBuffer = src->CmdBuffer;
    d->IdxBuffer = src->IdxBuffer;
    d->VtxBuffer = src->VtxBuffer;
    d->Flags = src->Flags;
    int keep = 0;
    for (int i = 0; i < d->CmdBuffer.Size; i++) {
        const ImDrawCmd& c = d->CmdBuffer[i];
        if (c.UserCallback == nullptr && c.TexRef._TexData == font && c.ElemCount > 0) d->CmdBuffer[keep++] = c;
    }
    d->CmdBuffer.resize(keep);
    d->_VtxWritePtr = d->VtxBuffer.Data + d->VtxBuffer.Size;
    d->_IdxWritePtr = d->IdxBuffer.Data + d->IdxBuffer.Size;
    d->_VtxCurrentIdx = (d->Flags & ImDrawListFlags_AllowVtxOffset) ? 0u : (unsigned)d->VtxBuffer.Size;
    return d;
}

// the window whose fade a window follows: a child window follows its parent, a pop-up or a tooltip is its own
ImGuiWindow* fadeOwner(ImGuiWindow* w) {
    while (w && (w->Flags & ImGuiWindowFlags_ChildWindow) && !(w->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Tooltip)) && w->ParentWindow) w = w->ParentWindow;
    return w;
}

void scaleAlpha(ImDrawList* l, float a) {
    for (ImDrawVert& v : l->VtxBuffer) {
        const ImU32 al = (ImU32)((float)((v.col >> IM_COL32_A_SHIFT) & 0xFF) * a + 0.5f);
        v.col = (v.col & ~IM_COL32_A_MASK) | (al << IM_COL32_A_SHIFT);
    }
}

}   // namespace

bool on() { return !gStill && !gReduced; }
void setStill(bool still) { gStill = still; }
void setReduced(bool reduced) { gReduced = reduced; }
bool busy() { return gBusyNow || gBusyLast; }

void frameBegin() {
    gBusyLast = gBusyNow;
    gBusyNow = false;
    gPending.clear();
    const int f = ImGui::GetFrameCount();
    if (f % 600 == 0) {   // forget what has not been drawn for ten seconds or more
        for (auto it = gGlide.begin(); it != gGlide.end();) it = it->second.frame < f - 600 ? gGlide.erase(it) : std::next(it);
        for (auto it = gSection.begin(); it != gSection.end();) it = it->second.frame < f - 600 ? gSection.erase(it) : std::next(it);
        for (auto it = gFade.begin(); it != gFade.end();) {
            if (it->second.last < f - 600) { freeLists(it->second.keep); it = gFade.erase(it); } else ++it;
        }
    }
}

float glide(ImGuiID id, float target, float tau, float eps) {
    const int f = ImGui::GetFrameCount();
    Glide& g = gGlide[id];
    // first seen, not drawn lately or motion off: the value is the target at once. A glide never marks the frame busy: the values it smooths
    // come with the receiver's own frames, and a few more frames at the idle rate finish it.
    if (!on() || g.frame < f - 30 || !std::isfinite(target) || !std::isfinite(g.v)) g.v = target;
    else if (g.frame != f) g.v = animlogic::glideStep(g.v, target, std::min(std::max(ImGui::GetIO().DeltaTime, 0.f), 0.25f), tau, eps);
    g.frame = f;
    return g.v;
}

void sectionGap() {
    ImGuiContext& g = *GImGui;
    ImGuiWindow* w = g.CurrentWindow;
    auto it = gPending.find(w);
    if (it == gPending.end()) return;
    std::vector<Pending>& v = it->second;
    ImVec2 c = ImGui::GetCursorScreenPos();
    while (!v.empty() && v.back().x >= c.x - 1.f) {   // the sections at this indent or deeper end at this header
        const Pending p = v.back();
        v.pop_back();
        if (w->DrawList->_ClipRectStack.Size != p.clipDepth) { v.clear(); break; }   // the clip stack moved under the section: leave it as it is
        const float h = std::max(0.f, c.y - p.startY);
        gSection[p.id].h = h;
        ImGui::PopClipRect();
        ImGui::SetCursorScreenPos(ImVec2(c.x, p.startY + p.e * h));
        c = ImGui::GetCursorScreenPos();
    }
}

bool sectionOpen(ImGuiID id, bool open) {
    ImGuiContext& g = *GImGui;
    ImGuiWindow* w = g.CurrentWindow;
    const int f = g.FrameCount;
    Section& s = gSection[id];
    const float target = open ? 1.f : 0.f;
    const bool fresh = s.frame < f - 2;   // first drawn, or not drawn lately (a window that opens with its sections open): no slide
    s.frame = f;
    // a header inside a table or columns: its body is drawn in channels that are merged later, so it cannot be clipped here
    const bool plain = !on() || fresh || g.CurrentTable != nullptr || w->DC.CurrentColumns != nullptr || w->DrawList->_Splitter._Count > 1;
    s.t = plain ? target : animlogic::paceStep(s.t, target, stepDt(), kSection);
    if (s.t == target) return open;
    gBusyNow = true;
    const float e = open ? animlogic::easeOut(s.t) : 1.f - animlogic::easeOut(1.f - s.t);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::PushClipRect(ImVec2(w->ClipRect.Min.x, w->ClipRect.Min.y), ImVec2(w->ClipRect.Max.x, std::max(w->ClipRect.Min.y, p.y + e * s.h)), true);
    gPending[w].push_back({id, p.y, p.x, e, w->DrawList->_ClipRectStack.Size});
    return true;
}

void afterRender(ImDrawData* dd) {
    ImGuiContext& g = *GImGui;
    // the sections no later header closed: they reach to the end of their window
    for (auto& [w, v] : gPending) for (const Pending& p : v) gSection[p.id].h = std::max(0.f, w->DC.CursorMaxPos.y - p.startY);
    gPending.clear();
    if (!on() || !dd) {
        for (Ghost& gh : gGhosts) freeLists(gh.lists);
        gGhosts.clear();
        for (auto& [id, fd] : gFade) freeLists(fd.keep);
        return;
    }
    const double now = g.Time;
    const int f = g.FrameCount;
    ImTextureData* font = g.IO.Fonts ? g.IO.Fonts->TexData : nullptr;
    std::unordered_map<ImGuiWindow*, float> alpha;   // the windows fading in, by their owner
    std::vector<ImGuiWindow*> popups;
    for (ImGuiWindow* w : g.Windows) {
        if (w->LastFrameActive != f || w->Hidden || fadeOwner(w) != w) continue;
        Fade& fd = gFade[w->ID];
        if (fd.last < f - 2) fd.t0 = now;   // it was not there: it comes up
        fd.last = f;
        const float a = animlogic::easeOut((float)((now - fd.t0) / kFadeIn));
        if (a < 1.f) { alpha[w] = a; gBusyNow = true; }
        if ((w->Flags & ImGuiWindowFlags_Popup) && !(w->Flags & ImGuiWindowFlags_Tooltip)) popups.push_back(w);
    }
    // pop-ups and menus that closed this frame: their last picture fades out
    for (auto& [id, fd] : gFade) {
        if (fd.last == f - 1 && !fd.keep.empty()) {
            Ghost gh;
            gh.lists = std::move(fd.keep);
            for (ImDrawList* l : gh.lists) { std::vector<ImU32> c((size_t)l->VtxBuffer.Size); for (int i = 0; i < l->VtxBuffer.Size; i++) c[(size_t)i] = l->VtxBuffer[i].col; gh.cols.push_back(std::move(c)); }
            gh.t0 = now; gh.tex = fd.tex;   // the copies point at the texture of their frame: a grown atlas (a new one) drops the ghost
            gGhosts.push_back(std::move(gh));
        }
        if (fd.last != f) freeLists(fd.keep);
    }
    // the windows fading in: every list of the window and its child windows
    if (!alpha.empty())
        for (ImGuiWindow* w : g.Windows) {
            if (w->LastFrameActive != f || w->Hidden) continue;
            auto a = alpha.find(fadeOwner(w));
            if (a != alpha.end()) scaleAlpha(w->DrawList, a->second);
        }
    // the open pop-ups keep a copy of this frame's picture, for the fade when they close (taken after the fade-in: it continues from there)
    for (ImGuiWindow* p : popups) {
        Fade& fd = gFade[p->ID];
        freeLists(fd.keep);
        fd.tex = font;
        for (ImGuiWindow* w : g.Windows)
            if (w->LastFrameActive == f && !w->Hidden && fadeOwner(w) == p && w->DrawList->VtxBuffer.Size > 0) fd.keep.push_back(copyList(w->DrawList, font));
    }
    for (size_t i = 0; i < gGhosts.size();) {
        Ghost& gh = gGhosts[i];
        const float a = 1.f - (float)((now - gh.t0) / kFadeOut);
        if (a <= 0.f || gh.tex != font) { freeLists(gh.lists); gGhosts.erase(gGhosts.begin() + (long)i); continue; }
        for (size_t k = 0; k < gh.lists.size(); k++) {
            ImDrawList* l = gh.lists[k];
            for (int v = 0; v < l->VtxBuffer.Size; v++) l->VtxBuffer[v].col = gh.cols[k][(size_t)v];
            scaleAlpha(l, a * a);
            dd->AddDrawList(l);
        }
        gBusyNow = true;
        i++;
    }
}

void shutdown() {
    for (Ghost& gh : gGhosts) freeLists(gh.lists);
    gGhosts.clear();
    for (auto& [id, fd] : gFade) freeLists(fd.keep);
    gFade.clear();
    gPending.clear();
}

}   // namespace anim
