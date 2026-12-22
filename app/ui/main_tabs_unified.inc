// The spectrum and the mode's tabs in one column, for a window (or a docked pane) too narrow for the right-hand column: a one-line header,
// the spectrum and waterfall, a thin splitter, the tabs. Included by main_tabs.cpp.
#include <map>
#include "ui/uni_split.h"
#include <sstream>

namespace {

struct UniSt { float top = 0.58f, side = 0.5f; bool col = false, user = false; };   // side: read and written back for older versions, not used; user: the divider was dragged

std::map<int, UniSt>& uniMap(App& a) {
    static std::map<int, UniSt> m;
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        std::stringstream ss(a.uniSplit);
        std::string item;
        while (std::getline(ss, item, ';')) {
            int fam = 0, c = 0, u = 0; float t = 0.58f, s = 0.5f;
            const int n = sscanf(item.c_str(), "%d=%f,%f,%d,%d", &fam, &t, &s, &c, &u);
            if (n >= 4) m[fam] = UniSt{(std::fabs(t - 0.38f) < 0.002f || std::fabs(t - 0.48f) < 0.002f) ? 0.58f : std::min(0.95f, std::max(0.05f, t)), std::min(0.8f, std::max(0.25f, s)), c != 0, n >= 5 && u != 0};
        }
    }
    return m;
}

void uniSave(App& a) {
    std::string out;
    char b[96];
    for (auto& kv : uniMap(a)) { snprintf(b, sizeof b, "%d=%.3f,%.3f,%d,%d;", kv.first, kv.second.top, kv.second.side, kv.second.col ? 1 : 0, kv.second.user ? 1 : 0); out += b; }
    a.uniSplit = out;
    savePrefs(a);
}

}  // namespace

void uniLayoutReset(App& a) { uniMap(a).clear(); a.uniSplit.clear(); }   // (uniMap has loaded first, so the cleared map is not filled again from the old text)

// the spectrum folded away in this mode: the same choice (and F6) in both layouts
bool uniSpecFolded(App& a) { return uniMap(a)[a.family].col; }
void uniSpecFold(App& a, bool fold) { uniMap(a)[a.family].col = fold; uniSave(a); }

template <class F> static void unifiedCentre(App& a, F tabs) {
    UniSt& st = uniMap(a)[a.family];
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 edge = ImGui::GetColorU32(ImGuiCol_Border);
    const ImGuiIO& io = ImGui::GetIO();
    bool changed = false;
    if (inputmap::pressed(inputmap::Action::UnifiedColumn)) { st.col = !st.col; changed = true; }   // F6 by default

    // ---- the header: a tool-window title bar with a fold arrow and a 1 px rule under it
    {
        char t[160];
        snprintf(t, sizeof t, "SPECTRUM  %.4f MHz%s", radioCenterMhz(a), a.engine.running() ? "" : "  stopped");
        bool open = !st.col;
        if (kit::panelHeader(t, &open)) { st.col = !open; changed = true; }
        kit::tooltip(tr(st.col ? "Show the spectrum and waterfall" : "Fold the spectrum and waterfall to a strip"), "F6");
    }
    const float gap = 5 * gUi;
    const ImVec2 rest = ImGui::GetContentRegionAvail();
    gSpectrumInShell = true;
    auto drawSpec = [&](ImVec2 sz) {
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::BeginChild("##uniSpec", sz, 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PopStyleVar();
        // the divider moves both ways (#304): it is clamped to 20 - 80 % in spectrumWaterfall; it used to be held at 50 % here, so the spectrum could not grow
        spectrumWaterfall(a, specWaterfallSplit(), true);
        ImGui::EndChild();
    };
    float specH = 0;
    auto splitBar = [&] {
        ImGui::InvisibleButton("##uniSplit", ImVec2(rest.x, gap));
        const bool hov = ImGui::IsItemHovered(), act = ImGui::IsItemActive();
        if (hov || act) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax();
        const float m = std::floor((p0.y + p1.y) * 0.5f);
        dl->AddLine(ImVec2(p0.x, m), ImVec2(p1.x, m), (hov || act) ? ImGui::GetColorU32(ImGuiCol_SeparatorHovered) : edge, 1.f);
        if (hov && ImGui::IsMouseDoubleClicked(0)) { st.top = 0.58f; st.user = false; changed = true; }   // the automatic size again
        else if (act && ImGui::IsMouseDragging(0, 0) && io.MouseDelta.y != 0) { st.top = unisplit::dragTop(specH, io.MouseDelta.y, rest.y); st.user = true; changed = true; }
    };
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
    if (st.col) {
        ImGui::BeginChild("##uniTabs", ImVec2(0, 0), 0);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImGui::GetStyle().ItemSpacing);
        tabs();
        ImGui::PopStyleVar();
        ImGui::EndChild();
    } else {
        specH = unisplit::specHeight(rest.y, gap, st.top, st.user, gUi);
        drawSpec(ImVec2(0, specH));
        splitBar();
        ImGui::BeginChild("##uniTabs", ImVec2(0, 0), 0);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImGui::GetStyle().ItemSpacing);
        tabs();
        ImGui::PopStyleVar();
        ImGui::EndChild();
    }
    ImGui::PopStyleVar();
    gSpectrumInShell = false;
    if (changed) uniSave(a);
}
