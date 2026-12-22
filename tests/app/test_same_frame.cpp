// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Skipping a frame that is on the screen already (app/gfx/same_frame.h): only an identical picture is skipped, and never for long.
#include "../../app/gfx/same_frame.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, what) do { if (!(c)) { failures++; std::printf("FAIL: %s\n", what); } } while (0)

int main() {
    ImGui::CreateContext();
    ImDrawList list(ImGui::GetDrawListSharedData());
    ImDrawVert v[4] = {};
    for (int i = 0; i < 4; i++) { v[i].pos = ImVec2((float)(i & 1) * 10, (float)(i >> 1) * 10); v[i].col = 0xFFFFFFFF; }
    const ImDrawIdx idx[6] = {0, 1, 2, 1, 2, 3};
    for (const ImDrawVert& x : v) list.VtxBuffer.push_back(x);
    for (ImDrawIdx i : idx) list.IdxBuffer.push_back(i);
    list.CmdBuffer.clear();
    ImDrawCmd cmd;
    cmd.ElemCount = 6; cmd.ClipRect = ImVec4(0, 0, 100, 100);
    list.CmdBuffer.push_back(cmd);
    ImDrawData dd;
    dd.Valid = true;
    dd.CmdLists.push_back(&list);
    dd.CmdListsCount = 1;
    float clear[4] = {0, 0, 0, 1};

    gfx::SameFrame s;
    double t = 10;
    auto same = [&](uint32_t uploads = 0) { t += 0.01; return s.unchanged(&dd, 800, 600, clear, uploads, t); };
    CHECK(!same(), "the first frame is drawn");
    CHECK(same(), "the same frame again is skipped");
    list.VtxBuffer[2].col = 0xFF0000FF;
    CHECK(!same(), "a changed colour is drawn");
    CHECK(same(), "and then skipped");
    list.VtxBuffer[3].pos.x += 0.25f;
    CHECK(!same(), "a moved vertex is drawn");
    list.CmdBuffer[0].ClipRect.w = 50;
    CHECK(!same(), "a changed clip is drawn");
    list.IdxBuffer[5] = 0;
    CHECK(!same(), "a changed index is drawn");
    list.VtxBuffer.push_back(v[0]);
    CHECK(!same(), "one more vertex is drawn");
    clear[0] = 0.5f;
    CHECK(!same(), "another background is drawn");
    CHECK(same(), "still: skipped");
    CHECK(!same(1), "a texture upload is drawn (a waterfall row)");
    CHECK(!same(1), "the frame after it is drawn once more, then compared");
    CHECK(same(1), "then skipped");
    CHECK(!s.unchanged(&dd, 801, 600, clear, 1, t += 0.01), "a resized window is drawn");
    CHECK(!same(1), "and back");
    CHECK(same(1), "still again");
    t += gfx::SameFrame::kRefreshS;
    CHECK(!same(1), "drawn at least once a second");
    list.CmdBuffer[0].UserCallback = [](const ImDrawList*, const ImDrawCmd*) {};
    CHECK(!same(1) && !same(1), "a callback is always drawn");
    dd.CmdLists.clear();
    ImGui::DestroyContext();
    std::printf(failures ? "same frame: %d failure(s)\n" : "same frame: ok\n", failures);
    return failures ? 1 : 0;
}
