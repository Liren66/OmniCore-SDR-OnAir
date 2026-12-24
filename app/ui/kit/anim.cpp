// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The interface's movement (anim.h). Three kinds:
// - sections: while one slides, its body is drawn in full but clipped at the height reached so far, and the next section's header is put
//   right under that height, so everything below moves with it. The end of a body is the next header at the same indent; the last section
//   of a window ends at the window's end.
// - windows: a window (a pop-up, a menu, a panel) that was not there two frames ago starts transparent and comes up to full over 140 ms; the
//   alpha of its finished vertices is scaled after ImGui::Render(). A pop-up or menu that closes leaves a copy of its last picture that
//   fades out over 120 ms (only what was drawn from the font atlas: no picture of a closed window's textures is kept).
//   A pop-up or menu also comes the last few pixels from the side it opens from.
// - values: glide() is an exponential approach per id; slide(), colour(), state() and controlCol() the same for what a click or the mouse moves.
//   Dear ImGui's own controls, tree arrows and tab lines come here through its OnAir hooks (imgui.h), set only while the interface moves.
#include "anim.h"
#include "anim_logic.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace anim {
namespace {

constexpr float kSection = 0.16f, kFadeIn = 0.14f, kFadeOut = 0.12f;
int gTick = 1000;   // tick(); past every "not seen" date of the maps below
constexpr float kHotIn = 0.022f, kHotOut = 0.05f;   // a control's fill: time constants

bool gStill = false, gReduced = false;
bool gBusyNow = false, gBusyLast = false;

struct Glide { float v = 0; int frame = -1000; };
std::unordered_map<ImGuiID, Glide> gGlide;

struct Shade { ImVec4 c, from, to; float t = 1; int frame = -1000; };
std::unordered_map<ImGuiID, Shade> gShade;                         // colour()
struct Control { ImVec4 c; int frame = -1000; };
std::unordered_map<ImGuiID, Control> gControl;                     // only the controls whose fill is not at rest
struct Pace { float t = 0; int frame = -1000; };
std::unordered_map<ImGuiID, Pace> gPace;                           // state(), the tree arrows on their way
std::unordered_set<ImGuiWindow*> gOwnFade;                         // fadeThisWindow()

struct Section { float t = 0, h = 0; int frame = -1000; };
std::unordered_map<ImGuiID, Section> gSection;
bool gSectionIsOpen = false;                                       // sectionIsOpen()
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
    while (w && gOwnFade.count(w) == 0 && (w->Flags & ImGuiWindowFlags_ChildWindow) && !(w->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Tooltip)) && w->ParentWindow) w = w->ParentWindow;
    return w;
}

void scaleAlpha(ImDrawList* l, float a) {
    for (ImDrawVert& v : l->VtxBuffer) {
        const ImU32 al = (ImU32)((float)((v.col >> IM_COL32_A_SHIFT) & 0xFF) * a + 0.5f);
        v.col = (v.col & ~IM_COL32_A_MASK) | (al << IM_COL32_A_SHIFT);
    }
}

ImVec4 lerp(const ImVec4& a, const ImVec4& b, float t) { return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t); }
bool sameColour(const ImVec4& a, const ImVec4& b) { return std::fabs(a.x - b.x) + std::fabs(a.y - b.y) + std::fabs(a.z - b.z) + std::fabs(a.w - b.w) < 0.012f; }

// a list moved up or down as a whole
void shiftList(ImDrawList* l, float dy) {
    for (ImDrawVert& v : l->VtxBuffer) v.pos.y += dy;
    for (ImDrawCmd& c : l->CmdBuffer) { c.ClipRect.y = std::max(0.f, c.ClipRect.y + dy); c.ClipRect.w = std::max(c.ClipRect.y, c.ClipRect.w + dy); }
}

unsigned int fadeHook(ImGuiID id, unsigned int base, unsigned int target, bool hot) { return controlCol(id, base, target, hot); }
float turnHook(ImGuiID id, bool open, bool toggled) {
    const int f = gTick;
    auto it = gPace.find(id);
    if (it == gPace.end()) {
        if (!toggled) return open ? 1.f : 0.f;   // at rest: nothing kept for it
        it = gPace.emplace(id, Pace{open ? 0.f : 1.f, f}).first;
    } else if (it->second.frame < f - 2) it->second.t = toggled ? (open ? 0.f : 1.f) : (open ? 1.f : 0.f);
    Pace& p = it->second;
    const float target = open ? 1.f : 0.f;
    if (p.frame != f || toggled) p.t = animlogic::paceStep(p.t, target, stepDt(), kSection);
    p.frame = f;
    const float t = p.t;
    if (t == target) { gPace.erase(it); return target; }
    gBusyNow = true;
    return open ? animlogic::easeOut(t) : 1.f - animlogic::easeOut(1.f - t);
}
bool tabLineHook(ImGuiID bar, float* x0, float* x1) {
    const float a = slide(bar ^ 0x7AB11E01u, *x0), b = slide(bar ^ 0x7AB11E02u, *x1);
    const bool moving = a != *x0 || b != *x1;
    *x0 = a; *x1 = b;
    return moving;
}

}   // namespace

bool on() { return !gStill && !gReduced; }
void setStill(bool still) { gStill = still; }
void setReduced(bool reduced) { gReduced = reduced; }
void moving() { gBusyNow = true; }
bool busy() { return gBusyNow || gBusyLast; }

void frameBegin() {
    gBusyLast = gBusyNow;
    gBusyNow = false;
    gPending.clear();
    const int f = ++gTick;
    ImGuiFadeHook = on() ? fadeHook : nullptr;
    ImGuiTurnHook = on() ? turnHook : nullptr;
    ImGuiTabLineHook = on() ? tabLineHook : nullptr;
    if (!on()) { gControl.clear(); gPace.clear(); }
    else for (auto it = gControl.begin(); it != gControl.end();) it = it->second.frame < f - 2 ? gControl.erase(it) : std::next(it);   // gone from the screen
    if (f % 600 == 0) {   // forget what has not been drawn for ten seconds or more
        for (auto it = gGlide.begin(); it != gGlide.end();) it = it->second.frame < f - 600 ? gGlide.erase(it) : std::next(it);
        for (auto it = gShade.begin(); it != gShade.end();) it = it->second.frame < f - 600 ? gShade.erase(it) : std::next(it);
        for (auto it = gPace.begin(); it != gPace.end();) it = it->second.frame < f - 600 ? gPace.erase(it) : std::next(it);
        for (auto it = gSection.begin(); it != gSection.end();) it = it->second.frame < f - 600 ? gSection.erase(it) : std::next(it);
        for (auto it = gFade.begin(); it != gFade.end();) {
            if (it->second.last < f - 600) { freeLists(it->second.keep); it = gFade.erase(it); } else ++it;
        }
    }
}

float glide(ImGuiID id, float target, float tau, float eps) {
    const int f = gTick;
    Glide& g = gGlide[id];
    // first seen, not drawn lately or motion off: the value is the target at once. A glide never marks the frame busy: the values it smooths
    // come with the receiver's own frames, and a few more frames at the idle rate finish it.
    if (!on() || g.frame < f - 30 || !std::isfinite(target) || !std::isfinite(g.v)) g.v = target;
    else if (g.frame != f) g.v = animlogic::glideStep(g.v, target, std::min(std::max(ImGui::GetIO().DeltaTime, 0.f), 0.25f), tau, eps);
    g.frame = f;
    return g.v;
}

int tick() { return gTick; }

float slide(ImGuiID id, float target, float tau, float eps) {
    const float v = glide(id, target, tau, eps);
    if (v != target) gBusyNow = true;
    return v;
}

ImVec4 colour(ImGuiID id, const ImVec4& target, float seconds) {
    const int f = gTick;
    Shade& s = gShade[id];
    if (!on() || s.frame < f - 30) { s.c = s.from = s.to = target; s.t = 1.f; }
    else if (s.frame != f) {
        if (!sameColour(s.to, target)) { s.from = s.c; s.to = target; s.t = 0.f; }
        if (s.t < 1.f) { s.t = animlogic::paceStep(s.t, 1.f, stepDt(), seconds); s.c = lerp(s.from, s.to, animlogic::easeOut(s.t)); }
        else s.c = s.to = target;   // a colour that drifts slowly is followed at once
    }
    if (s.t < 1.f) gBusyNow = true;
    s.frame = f;
    return s.c;
}

ImU32 controlCol(ImGuiID id, ImU32 base, ImU32 target, bool hot) {
    if (!on()) return target;
    auto it = gControl.find(id);
    if (it == gControl.end()) {
        if (!hot) return target;   // at rest: nothing kept for it
        it = gControl.emplace(id, Control{}).first;
    }
    const int f = gTick;
    Control& c = it->second;
    ImVec4 to = ImGui::ColorConvertU32ToFloat4(target);
    if (c.frame < f - 2) {
        c.c = ImGui::ColorConvertU32ToFloat4(base);
        if (c.c.w <= 0.f) c.c = ImVec4(to.x, to.y, to.z, 0.f);   // out of nothing: only the strength changes
    }
    if (to.w <= 0.f) to = ImVec4(c.c.x, c.c.y, c.c.z, 0.f);
    if (c.frame != f) {
        const float k = 1.f - std::exp(-stepDt() / (hot ? kHotIn : kHotOut));
        c.c = lerp(c.c, to, k);
        c.frame = f;
    }
    if (sameColour(c.c, to)) {
        if (!hot) { gControl.erase(it); return target; }
        c.c = to;
        return target;
    }
    gBusyNow = true;
    return ImGui::ColorConvertFloat4ToU32(c.c);
}

float state(ImGuiID id, bool on_, float seconds) {
    const int f = gTick;
    Pace& p = gPace[id];
    const float target = on_ ? 1.f : 0.f;
    if (!on() || p.frame < f - 30) p.t = target;
    else if (p.frame != f) p.t = animlogic::paceStep(p.t, target, stepDt(), seconds);
    p.frame = f;
    if (p.t != target) gBusyNow = true;
    return on_ ? animlogic::easeOut(p.t) : 1.f - animlogic::easeOut(1.f - p.t);
}

void fadeThisWindow() { gOwnFade.insert(ImGui::GetCurrentWindow()); }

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

bool sectionIsOpen() { return gSectionIsOpen; }

bool sectionOpen(ImGuiID id, bool open) {
    gSectionIsOpen = open;
    ImGuiContext& g = *GImGui;
    ImGuiWindow* w = g.CurrentWindow;
    const int f = gTick;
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
        for (ImGuiWindow* w : g.Windows) if (w->LastFrameActive == g.FrameCount && !w->Hidden) gFade[w->ID].last = gTick;   // on the screen already when the movement comes back
        return;
    }
    const double now = g.Time;
    const int f = gTick;   // what is remembered is dated by it, as the clean-up in frameBegin() expects; the windows' own dates are ImGui's
    ImTextureData* font = g.IO.Fonts ? g.IO.Fonts->TexData : nullptr;
    std::unordered_map<ImGuiWindow*, float> alpha;   // the windows fading in, by their owner
    std::vector<ImGuiWindow*> popups;
    for (ImGuiWindow* w : g.Windows) {
        if (w->LastFrameActive != g.FrameCount || w->Hidden || fadeOwner(w) != w) continue;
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
            if (w->LastFrameActive != g.FrameCount || w->Hidden) continue;
            auto a = alpha.find(fadeOwner(w));
            if (a == alpha.end()) continue;
            scaleAlpha(w->DrawList, a->second);
            const ImGuiWindow* o = a->first;   // a pop-up or menu comes from the side it opens from: down from its button, or up when it opens above
            if (!(o->Flags & ImGuiWindowFlags_Popup) || (o->Flags & (ImGuiWindowFlags_Tooltip | ImGuiWindowFlags_Modal))) continue;
            const bool above = o->Pos.y + o->Size.y * 0.5f < g.IO.MousePos.y;
            const float dy = std::floor((1.f - a->second) * g.FontSize * 0.45f + 0.5f);
            if (dy > 0.f) shiftList(w->DrawList, above ? dy : -dy);
        }
    // the open pop-ups keep a copy of this frame's picture, for the fade when they close (taken after the fade-in: it continues from there)
    for (ImGuiWindow* p : popups) {
        Fade& fd = gFade[p->ID];
        freeLists(fd.keep);
        fd.tex = font;
        for (ImGuiWindow* w : g.Windows)
            if (w->LastFrameActive == g.FrameCount && !w->Hidden && fadeOwner(w) == p && w->DrawList->VtxBuffer.Size > 0) fd.keep.push_back(copyList(w->DrawList, font));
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
    gOwnFade.clear();
    ImGuiFadeHook = nullptr; ImGuiTurnHook = nullptr; ImGuiTabLineHook = nullptr;
}

}   // namespace anim
