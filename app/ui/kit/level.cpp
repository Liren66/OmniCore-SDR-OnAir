// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The level bar of the interface (kit.h: LevelSpec): a dark track cut into fine segments. The unlit ones show the scale and its warning and
// error zones faintly, the lit ones the value, one bright segment the highest value of the last moments. The rules are in level_logic.h.
#include "kit.h"
#include "anim.h"
#include "level_logic.h"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <unordered_map>

namespace kit {
namespace {

struct State { level::Follow f; int frame = -1000; double time = 0; };
std::unordered_map<ImGuiID, State> gLevels;

ImVec4 mix(const ImVec4& a, const ImVec4& b, float t) { return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t); }

const level::Follow& follow(ImGuiID id, float frac, const LevelSpec& s) {
    const int f = anim::tick();
    static int swept = 0;
    if (f - swept >= 600) {   // forget the bars that have not been drawn for a while
        swept = f;
        for (auto it = gLevels.begin(); it != gLevels.end();) it = it->second.frame < f - 600 ? gLevels.erase(it) : std::next(it);
    }
    State& st = gLevels[id];
    if (st.frame != f) {
        const bool move = anim::on() && st.frame >= f - 30;   // not drawn lately: at its value at once
        const float target = s.dim ? 0.f : frac;
        st.f.step(target, s.dim ? -1.f : s.peak, s.clip, (float)(ImGui::GetTime() - st.time), move);
        st.time = ImGui::GetTime();
        // a large way to go (the receiver started or stopped) gets smooth frames; the small steps of a running level come with its own frames
        if (move && std::fabs(level::clamp01(target) - st.f.v) > 0.05f) anim::moving();
        st.frame = f;
    }
    return st.f;
}

}   // namespace

void levelBar(ImDrawList* dl, ImGuiID id, ImVec2 p, ImVec2 size, float frac, const LevelSpec& s) {
    const Tokens& k = tokens();
    const level::Follow& f = follow(id, frac, s);
    p.x = std::floor(p.x); p.y = std::floor(p.y);
    const float one = std::max(1.f, std::floor(px(1)));
    const float h = std::max(3 * one, std::floor(size.y));
    const level::Cells c = level::cells(size.x - 2 * one, gUi);
    const float x0 = p.x + one, y0 = p.y + one, y1 = p.y + h - one, right = x0 + c.width();
    dl->AddRectFilled(p, ImVec2(right + one, p.y + h), u32(k.well));
    const ImVec4 base = s.colour.w > 0 ? s.colour : k.ok;
    const bool low = s.lowAt > 0 && f.v < s.lowAt;                 // too weak to be of use: no colour yet
    const int noise = s.noiseAt > 0 ? level::at(c.n, s.noiseAt) : 0;   // up to here it is noise, not signal
    const int peak = !s.dim && s.hold && f.peak > 0.01f ? level::at(c.n, f.peak) : -1;
    for (int i = 0; i < c.n; i++) {
        const int z = level::zone(i, c.n, s.warnAt, s.errorAt);
        const ImVec4& zc = z == 2 ? k.error : z == 1 ? k.warn : base;
        const ImVec4 off = mix(k.well, z ? zc : k.text, z ? 0.30f : 0.11f);
        ImVec4 on = z ? zc : (low || i < noise) ? mix(k.well, k.text, 0.50f) : zc;
        float t = level::lit(i, c.n, f.v);
        if (i == peak && t <= 0.f) { on = z ? zc : mix(k.well, k.text, 0.85f); t = 1.f; }   // above the lit part: the held peak
        if (i == c.n - 1 && f.clip > 0.f) { on = k.error; t = 1.f; }
        const float x = x0 + (float)i * c.pitch;
        dl->AddRectFilled(ImVec2(x, y0), ImVec2(x + c.pitch - c.gap, y1), u32(t > 0.f ? mix(off, on, t) : off));
    }
    const float w = c.width();
    if (s.ticks > 0 && w >= (float)s.ticks * px(7)) {   // the scale: a short line under each step, where there is room for it
        const ImU32 col = u32(mix(k.well, k.textDim, 0.75f));
        for (int i = 0; i <= s.ticks; i++) {
            const float x = std::floor(x0 + (w - one) * (float)i / (float)s.ticks);
            dl->AddRectFilled(ImVec2(x, p.y + h + one), ImVec2(x + one, p.y + h + 3 * one), col);
        }
    }
    if (s.mark >= 0.f) {   // a set level: the squelch, the target
        const float x = std::floor(x0 + (w - 2 * one) * level::clamp01(s.mark));
        dl->AddRectFilled(ImVec2(x - one, p.y - one), ImVec2(x + 3 * one, p.y + h + one), u32(k.well));
        dl->AddRectFilled(ImVec2(x, p.y - 2 * one), ImVec2(x + 2 * one, p.y + h + 2 * one), u32(s.markColour.w > 0 ? s.markColour : k.warn));
    }
}

void levelItem(const char* id, float frac, ImVec2 size, const LevelSpec& s) {
    if (size.x <= 0) size.x = std::max(px(20), ImGui::GetContentRegionAvail().x + size.x);
    if (size.y <= 0) size.y = px(9);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float row = std::max(size.y, s.rowH);
    ImGui::Dummy(ImVec2(size.x, row));
    if (ImGui::IsItemVisible()) levelBar(ImGui::GetWindowDrawList(), ImGui::GetID(id), ImVec2(p.x, p.y + std::floor((row - size.y) * 0.5f)), size, frac, s);
}

void levelText(const char* id, float frac, ImVec2 size, const char* text, const LevelSpec& s) {
    const Tokens& k = tokens();
    const ImVec2 ts = ImGui::CalcTextSize(text), p = ImGui::GetCursorScreenPos();
    const float ladder = std::floor(px(5)), w = std::max(size.x, ts.x + px(10)), h = std::max(size.y, ts.y + ladder);
    ImGui::Dummy(ImVec2(w, h));
    if (!ImGui::IsItemVisible()) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), u32(k.well));
    dl->AddText(ImVec2(p.x + std::floor((w - ts.x) * 0.5f), p.y + std::floor((h - ladder - ts.y) * 0.5f)), u32(s.dim ? k.textDim : k.text), text);
    levelBar(dl, ImGui::GetID(id), ImVec2(p.x, p.y + h - ladder), ImVec2(w, ladder), frac, s);
}

}   // namespace kit
