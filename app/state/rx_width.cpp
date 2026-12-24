// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The capture width control and its saved value (rx_width.h): one row in every mode's section of the side panel.
#include "rx_width.h"
#include "../app.h"
#include "../ui/panel_layout.h"
#include <cstdio>
#include <string>

// saved per mode (the same id as the sample rate: each protocol entry of a shared receiver has its own); VDL2, TETRA and TETRAPOL kept their keys
static std::string key(const App& a) { return rxWidthKey(rateModeId(a)); }

static double savedWidth(const App& a) {
    const double w = plat::prefs().getD(key(a).c_str(), 0);
    return w > 0 && std::isfinite(w) ? w : 0;
}
static bool customOf(const App& a) { return bwCustomTicked((int)plat::prefs().getI((key(a) + ".custom").c_str(), -1), savedWidth(a)); }

// 0 (the mode's own standard bandwidth) unless the user ticked Custom
double rxWidthMhz(const App& a) { return rxWidthLoad(plat::prefs(), rateModeId(a)); }

static std::string bwText(double mhz) {
    char b[32];
    if (mhz < 1) std::snprintf(b, sizeof b, "%g kHz", mhz * 1e3);
    else std::snprintf(b, sizeof b, "%g MHz", mhz);
    return b;
}

bool captureRowShown(const App& a) {
    if (a.family < 0 || a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return false;
    const DeviceInfo& d = a.devices[a.devIdx];
    return d.isRadio() || d.kind == DeviceInfo::Synthetic;
}

// Applies a changed width / rate choice of this mode: applyBandwidth(), a restart when the radio's rate or filter changed, and when the driver
// refuses the new setting its own message and the previous setting back. Shared by the row and the remote API.
static void applyWidthChange(App& a, bool custom, bool custom0, double saved, bool changedWidth) {
    const std::string pk = key(a);
    const double oldRate = a.tune.sampleRate, oldBw = a.tune.bandwidthMhz;
    a.tune.centerHz = a.freqMhz * 1e6;
    a.rateRefusal.clear();
    applyBandwidth(a);
    if (a.engine.running() && (a.tune.sampleRate != oldRate || a.tune.bandwidthMhz != oldBw)) {
        startReceiver(a);
        if (!a.engine.running() && custom && changedWidth) {   // the driver refused the width's rate: its own words, the previous setting is back
            const std::string why = a.engine.startError();
            a.rateRefusal = bwText(a.tune.bandwidthMhz) + " refused by the radio" + (why.empty() ? std::string() : ": " + why) + "; back to the previous setting";
            a.engine.log(a.rateRefusal);
            plat::prefs().setI((pk + ".custom").c_str(), custom0 ? 1 : 0);   // the setting from before
            plat::prefs().setD(pk.c_str(), saved);
            plat::prefs().flush();
            applyBandwidth(a);
            startReceiver(a);
        }
    }
}

// The warning beside a custom width: the rate that carries it against this radio's list and the decoder's need. Only a warning, never a refusal.
static std::string widthWarning(const App& a) {
    if (!(rxWidthMhz(a) > 0) || a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return "";
    const DeviceInfo& d = a.devices[a.devIdx];
    if (!(d.isRadio() || d.kind == DeviceInfo::Synthetic)) return "";
    return rxWidthWarning(a.tune.sampleRate, dect2::rateLimitsOf(d), modeMinSampleRate(a));
}

// "Reset to default": the mode's own bandwidth and sample rate again (the custom values stay saved for the next tick)
static void resetToDefault(App& a) {
    const std::string pk = key(a);
    const bool custom0 = customOf(a);
    const double saved = savedWidth(a);
    plat::prefs().setI((pk + ".custom").c_str(), 0);
    plat::prefs().flush();
    if (a.chosenRateHz > 0) chooseSampleRate(a, 0);   // restarts the receiver itself
    applyWidthChange(a, false, custom0, saved, false);
}

// The "Capture width" row of every mode: Auto (the mode's own width), a list, or any typed width. Nothing is limited here: any width goes
// to the plan, and a limit only warns.
void rxWidthControl(App& a, bool vertical) {
    if (a.family < 0 || a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return;
    const bool custom0 = customOf(a);
    const double saved = savedWidth(a);
    const double stdBw = a.autoBwMhz > 0 ? a.autoBwMhz : a.tune.bandwidthMhz;
    const double shown = custom0 && saved > 0 ? saved : stdBw > 0 ? stdBw : 1.0;
    static const double kPre[] = {0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 50.0, 100.0};
    double pick = -1;   // a width in MHz; 0: the mode's own again
    bool openCustom = false;
    const char* tip = tr("How much spectrum the radio captures around the frequency. Auto is the mode's own width.");
    if (vertical) panel::gridRow(tr("Capture width"), tip);
    else { flowNext(10 * gUi); ImGui::TextDisabled("%s", tr("Capture width")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(130 * gUi); }
    const std::string own = std::string(tr("Auto")) + " (" + bwText(stdBw) + ")", pv = custom0 ? bwText(shown) : own;
    if (ImGui::BeginCombo("##rxbw", pv.c_str())) {
        if (ImGui::Selectable(own.c_str(), !custom0) && custom0) pick = 0;
        for (double p : kPre) { const std::string l = bwText(p); if (ImGui::Selectable(l.c_str(), custom0 && shown == p)) pick = p; }
        if (ImGui::Selectable(tr("Other…"))) openCustom = true;
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip));
    static char typed[32] = "1";
    if (openCustom) { std::snprintf(typed, sizeof typed, "%g", shown); ImGui::OpenPopup("##rxbwc"); }
    if (ImGui::BeginPopup("##rxbwc")) {
        ImGui::TextDisabled("%s", tr("Bandwidth: a number in MHz, or with k for kHz (250k)"));
        ImGui::SetNextItemWidth(120 * gUi);
        if (openCustom) ImGui::SetKeyboardFocusHere();
        const bool enter = ImGui::InputText("##rxbwv", typed, sizeof typed, ImGuiInputTextFlags_EnterReturnsTrue);
        if (ImGui::Button(tr("Apply")) || enter) { const double v = parseWidthMhz(typed); if (v > 0) pick = v; ImGui::CloseCurrentPopup(); }   // not a width: nothing changes
        ImGui::EndPopup();
    }
    if (const std::string w = widthWarning(a); !w.empty()) {   // a warning, never a refusal
        if (vertical) { ImGui::PushTextWrapPos(0.f); ImGui::TextColored(ImVec4(0.9f, 0.7f, 0.28f, 1), "%s", w.c_str()); ImGui::PopTextWrapPos(); }
        else { ImGui::SameLine(0, 6 * gUi); ImGui::TextColored(ImVec4(0.9f, 0.7f, 0.28f, 1), "!"); if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(w.c_str())); }
    }
    if (pick < 0) return;
    const std::string pk = key(a);
    plat::prefs().setI((pk + ".custom").c_str(), pick > 0 ? 1 : 0);
    if (pick > 0) plat::prefs().setD(pk.c_str(), pick);
    plat::prefs().flush();
    applyWidthChange(a, pick > 0, custom0, saved, true);
}

// The remote API and the MCP tool: the same as ticking Custom and typing a width (0: the mode's own again).
void rxWidthSetFromApi(App& a, double widthMhz) {
    if (a.family < 0 || a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return;
    const std::string pk = key(a);
    const bool custom0 = customOf(a);
    const double saved = savedWidth(a);
    a.rateRefusal.clear();
    if (widthMhz > 0 && std::isfinite(widthMhz)) {
        plat::prefs().setI((pk + ".custom").c_str(), 1);
        plat::prefs().setD(pk.c_str(), widthMhz);
    } else {
        plat::prefs().setI((pk + ".custom").c_str(), 0);
    }
    plat::prefs().flush();
    applyWidthChange(a, widthMhz > 0, custom0, saved, true);
}

// "Reset this mode" and its Undo (app/ui/kit/mode_actions.cpp): the saved Custom tick, the width and the chosen rate of this mode
RxWidthSnap rxWidthSnapshot(const App& a) {
    RxWidthSnap s;
    s.custom = plat::prefs().getI((key(a) + ".custom").c_str(), -1);
    s.widthMhz = plat::prefs().getD(key(a).c_str(), 0);
    s.chosenRateHz = a.chosenRateHz;
    return s;
}
bool rxWidthIsCustom(const App& a) { return customOf(a) || a.chosenRateHz > 0; }
void rxWidthReset(App& a) { resetToDefault(a); }
void rxWidthRestore(App& a, const RxWidthSnap& s) {
    const bool custom0 = customOf(a);
    const double saved = savedWidth(a);
    if (s.custom >= 0) plat::prefs().setI((key(a) + ".custom").c_str(), s.custom);
    plat::prefs().setD(key(a).c_str(), s.widthMhz);
    plat::prefs().flush();
    if (s.chosenRateHz > 0 && a.chosenRateHz != s.chosenRateHz) restoreSampleRate(a, s.chosenRateHz);   // restarts the receiver itself
    applyWidthChange(a, customOf(a), custom0, saved, true);
}
