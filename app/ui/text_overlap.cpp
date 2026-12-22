// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The automatic overlap check of the --shot runs (5.5): after the picture, every piece of text of the frame is read back from the finished
// draw lists and pairs drawn over each other are written to the log as
//   overlap: <text A> | <text B> at x,y
// tools/ui_shots.sh counts these lines per shot. Every build can do it, with no hook in ImGui: a glyph is a quad textured from the font
// atlas, and its texture coordinates name the glyph (ImFontBaked::Glyphs), so the lines of text come back with their letters. Text drawn
// over a map or a sky plot on purpose (labels of aircraft, ships, satellites at their positions) is left out, as in layout_check.cpp.
#include "text_overlap.h"
#include "overlap_logic.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <unordered_map>

namespace {

struct GlyphRef { const ImFontGlyph* g; float size; };

// the quads of a glyph are found by their top-left texture corner, or by the bottom-right one when the left or top was cut by the clip rectangle
uint64_t uvKey(float u, float v) { return ((uint64_t)(uint32_t)std::lround(u * 65536.f) << 32) | (uint32_t)std::lround(v * 65536.f); }

void glyphMaps(std::unordered_map<uint64_t, GlyphRef>& tl, std::unordered_map<uint64_t, GlyphRef>& br) {
    ImFontAtlas* at = ImGui::GetIO().Fonts;
    if (!at || !at->Builder) return;
    ImStableVector<ImFontBaked, 32>& pool = at->Builder->BakedPool;
    for (int i = 0; i < pool.Size; i++) {
        const ImFontBaked& b = pool[i];
        if (b.WantDestroy) continue;
        for (const ImFontGlyph& g : b.Glyphs) {
            if (!g.Visible || g.U1 <= g.U0) continue;
            tl[uvKey(g.U0, g.V0)] = {&g, b.Size};
            br[uvKey(g.U1, g.V1)] = {&g, b.Size};
        }
    }
}

// the window drawn on purpose over its own text: maps, radars, sky plots (see layout_check.cpp's allow list)
bool labelsOnPurpose(const ImGuiWindow* w) {
    static const char* const kPanes[] = {"##adsb_l", "##ais_l", "##iri_l", "##gnss_l", "##mesh_l", "##sonde_l", "##adsbfull"};
    for (const ImGuiWindow* x = w; x; x = x->ParentWindow)
        for (const char* p : kPanes) if (std::strstr(x->Name, p)) return true;
    return false;
}

void appendUtf8(std::string& s, unsigned c) {
    if (c < 0x80) s += (char)c;
    else if (c < 0x800) { s += (char)(0xC0 | (c >> 6)); s += (char)(0x80 | (c & 0x3F)); }
    else if (c < 0x10000) { s += (char)(0xE0 | (c >> 12)); s += (char)(0x80 | ((c >> 6) & 0x3F)); s += (char)(0x80 | (c & 0x3F)); }
    else { s += (char)(0xF0 | (c >> 18)); s += (char)(0x80 | ((c >> 12) & 0x3F)); s += (char)(0x80 | ((c >> 6) & 0x3F)); s += (char)(0x80 | (c & 0x3F)); }
}

}   // namespace

int textOverlapReport(FILE* out) {
    ImGuiContext& g = *GImGui;
    std::unordered_map<uint64_t, GlyphRef> tl, br;
    glyphMaps(tl, br);
    if (tl.empty()) return 0;
    ImTextureData* font = g.IO.Fonts->TexData;
    std::vector<overlap::Run> runs;
    std::unordered_map<ImGuiWindow*, int> groupOf;
    for (ImGuiWindow* w : g.Windows) {
        if (w->LastFrameActive != g.FrameCount || w->Hidden || (w->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Tooltip))) continue;
        if (labelsOnPurpose(w)) continue;
        ImGuiWindow* root = w->RootWindow ? w->RootWindow : w;
        const int group = groupOf.emplace(root, (int)groupOf.size()).first->second;
        const ImDrawList* dl = w->DrawList;
        for (const ImDrawCmd& c : dl->CmdBuffer) {
            if (c.UserCallback || c.TexRef._TexData != font) continue;
            overlap::Run run;
            bool open = false;
            float lineY = 0, fs = 0, lastX1 = 0;
            ImU32 col = 0;
            auto close = [&] {
                if (!open) return;
                open = false;
                run.x0 = std::max(run.x0, c.ClipRect.x); run.y0 = std::max(run.y0, c.ClipRect.y);
                run.x1 = std::min(run.x1, c.ClipRect.z); run.y1 = std::min(run.y1, c.ClipRect.w);
                if (run.x1 - run.x0 >= 1.f && run.y1 - run.y0 >= 1.f) runs.push_back(run);
            };
            const ImDrawIdx* idx = dl->IdxBuffer.Data + c.IdxOffset;
            for (unsigned i = 0; i + 2 < c.ElemCount;) {
                const unsigned a = c.VtxOffset + idx[i], b = c.VtxOffset + idx[i + 1], d = c.VtxOffset + idx[i + 2];
                // a glyph quad: (v, v+1, v+2, v, v+2, v+3), top-left first and bottom-right third (ImFontBaked::RenderText)
                const bool quad = i + 5 < c.ElemCount && b == a + 1 && d == a + 2 && c.VtxOffset + idx[i + 3] == a && c.VtxOffset + idx[i + 4] == a + 2 && c.VtxOffset + idx[i + 5] == a + 3 && a + 3 < (unsigned)dl->VtxBuffer.Size;
                if (!quad) { close(); i += 3; continue; }
                const ImDrawVert& v0 = dl->VtxBuffer[(int)a];
                const ImDrawVert& v2 = dl->VtxBuffer[(int)d];
                const GlyphRef* ref = nullptr;
                if (auto t = tl.find(uvKey(v0.uv.x, v0.uv.y)); t != tl.end()) ref = &t->second;
                else if (auto r = br.find(uvKey(v2.uv.x, v2.uv.y)); r != br.end()) ref = &r->second;
                if (!ref) { close(); i += 6; continue; }
                const ImFontGlyph& gl = *ref->g;
                const float gh = gl.Y1 - gl.Y0, scale = gh > 0 ? (v2.pos.y - v0.pos.y) / gh : 1.f, size = ref->size * scale;
                const float ly = v0.pos.y - gl.Y0 * scale;   // the top of the line the glyph sits on
                const bool same = open && v0.col == col && std::fabs(ly - lineY) < 0.5f * fs && v0.pos.x >= lastX1 - 0.5f * fs && v0.pos.x - lastX1 < 1.2f * fs;
                if (!same) {
                    close();
                    run = overlap::Run();
                    run.group = group; run.x0 = v0.pos.x; run.y0 = v0.pos.y; run.x1 = v2.pos.x; run.y1 = v2.pos.y;
                    open = true; lineY = ly; fs = std::max(1.f, size); col = v0.col;
                } else if (v0.pos.x - lastX1 > 0.2f * fs) run.text += ' ';
                if (run.text.size() < 60) appendUtf8(run.text, gl.Codepoint);
                run.x0 = std::min(run.x0, v0.pos.x); run.y0 = std::min(run.y0, v0.pos.y);
                run.x1 = std::max(run.x1, v2.pos.x); run.y1 = std::max(run.y1, v2.pos.y);
                lastX1 = v2.pos.x;
                i += 6;
            }
            close();
        }
    }
    const std::vector<overlap::Hit> hits = overlap::find(runs);
    for (const overlap::Hit& h : hits)
        std::fprintf(out, "overlap: %s | %s at %.0f,%.0f (%.0f x %.0f px)\n", runs[(size_t)h.a].text.c_str(), runs[(size_t)h.b].text.c_str(), h.x, h.y, h.w, h.h);
    std::fprintf(out, "overlap: %zu pairs of text drawn over each other\n", hits.size());
    return (int)hits.size();
}
