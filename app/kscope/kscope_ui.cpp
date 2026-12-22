// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Advanced > Quansheng scope: a Quansheng UV-K1 / UV-K5 V3 with the KScope app on the F4HWN firmware, over its USB cable, sweeps a range and
// sends one level per channel (core/src/kscope). The window draws the levels and a max-hold line; a click on the trace makes the radio
// listen there (its own speaker). Levels only: nothing is decoded and the radio is not an I/Q source.
#include "app.h"
#include "i18n/i18n.h"
#include "../ui/kit/kit.h"
#include "dect2/esp32/esp32_port.h"
#include "dect2/kscope/kscope.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {
using namespace dect2;

struct State {
    kscope::Scope scope;
    std::vector<std::string> ports;
    int port = 0;
    bool scanned = false;
    float startMhz = 144.f, stopMhz = 146.f, stepKhz = 12.5f;
    int wait = 1;   // 0 fast, 1 normal, 2 precise
    bool am = false;
    std::string msg;
    std::vector<double> x, y, hold;
    uint64_t seenSweeps = 0;
    double listenMhz = 0;
};
State& S() { static State s; return s; }

kscope::Wait waitOf(int i) { return i == 0 ? kscope::Fast : i == 2 ? kscope::Precise : kscope::Normal; }

void connectRow(State& s) {
    if (!s.scanned) { s.ports = esp32::candidatePorts(); s.scanned = true; }
    if (s.scope.connected()) {
        ImGui::Text(tr("Connected: %s"), s.scope.portName().c_str());
        ImGui::SameLine();
        if (ImGui::Button(tr("Disconnect"))) s.scope.close();
        return;
    }
    if (s.ports.empty()) ImGui::TextDisabled("%s", tr("No serial port found. Plug the radio in with its USB cable (Mac and Linux)."));
    else {
        s.port = std::max(0, std::min(s.port, (int)s.ports.size() - 1));
        ImGui::SetNextItemWidth(220 * gUi);
        if (ImGui::BeginCombo("##ksport", s.ports[(size_t)s.port].c_str())) {
            for (int i = 0; i < (int)s.ports.size(); i++) if (ImGui::Selectable(s.ports[(size_t)i].c_str(), i == s.port)) s.port = i;
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (ImGui::Button(tr("Connect"))) {
            std::string err;
            s.msg = s.scope.open(s.ports[(size_t)s.port], err) ? std::string() : err;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button(tr("Rescan"))) s.ports = esp32::candidatePorts();
}

void rangeRow(State& s) {
    ImGui::SetNextItemWidth(90 * gUi); ImGui::InputFloat(tr("start MHz"), &s.startMhz, 0, 0, "%.4f");
    ImGui::SameLine(); ImGui::SetNextItemWidth(90 * gUi); ImGui::InputFloat(tr("stop MHz"), &s.stopMhz, 0, 0, "%.4f");
    ImGui::SameLine(); ImGui::SetNextItemWidth(70 * gUi); ImGui::InputFloat(tr("step kHz"), &s.stepKhz, 0, 0, "%.2f");
    const char* waits[] = {tr("Fast"), tr("Normal"), tr("Precise")};
    ImGui::SameLine(); ImGui::SetNextItemWidth(90 * gUi); ImGui::Combo("##kswait", &s.wait, waits, 3);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How long the radio waits on each channel before it reads the level: faster sweeps or steadier levels"));
    ImGui::BeginDisabled(!s.scope.connected());
    if (ImGui::Button(tr("Sweep"))) {
        const double step = std::fabs(s.stepKhz - 8.33f) < 0.01f ? 25000.0 / 3 : s.stepKhz * 1e3;
        if (!s.scope.setRange(s.startMhz * 1e6, s.stopMhz * 1e6, step, waitOf(s.wait))) s.msg = tr("Start must be below stop, and the step above 0.");
        else { s.msg.clear(); s.hold.clear(); s.seenSweeps = 0; }
    }
    ImGui::SameLine();
    if (ImGui::Button(tr("Stop"))) s.scope.stop();
    ImGui::SameLine();
    ImGui::Checkbox(tr("AM when listening"), &s.am);
    ImGui::EndDisabled();
}

void plotRow(State& s) {
    const kscope::Sweep sw = s.scope.sweep();
    const size_t n = sw.dbm.size();
    s.x.resize(n); s.y.resize(n);
    if (s.hold.size() != n) s.hold.assign(n, -160.0);
    for (size_t k = 0; k < n; k++) {
        s.x[k] = kscope::channelHz(sw.firstHz, sw.stepHz, (int)k) / 1e6;
        s.y[k] = std::isnan(sw.dbm[k]) ? -160.0 : (double)sw.dbm[k];   // a channel not measured yet sits at the bottom
        s.hold[k] = std::max(s.hold[k], s.y[k]);
    }
    s.seenSweeps = sw.sweeps;
    ImGui::TextDisabled(tr("%zu channels, %llu sweeps"), n, (unsigned long long)sw.sweeps);
    if (s.listenMhz > 0) { ImGui::SameLine(); ImGui::TextDisabled(tr("  listening on %.4f MHz"), s.listenMhz); }
    if (!plt::BeginPlot("##kscope", ImVec2(-1, 260 * gUi), plt::Flags_NoLegend | plt::Flags_NoTitle)) return;
    plt::SetupAxes("MHz", "dBm");
    if (n > 1) plt::SetupAxisLimits(plt::X1, s.x.front(), s.x.back(), plt::Cond_Always);
    plt::SetupAxisLimits(plt::Y1, -140, -20, plt::Cond_Once);
    if (n > 0) {
        plt::Spec h; h.LineColor = pal::accent(0.35f);
        plt::PlotLine("hold", s.x.data(), s.hold.data(), (int)n, h);
        plt::Spec l; l.LineColor = pal::accent(0.95f);
        plt::PlotLine("level", s.x.data(), s.y.data(), (int)n, l);
    }
    if (plt::IsPlotHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && n > 0 && s.scope.connected()) {   // a click: the radio listens there
        const double mhz = plt::GetPlotMousePos().x;
        size_t best = 0;
        for (size_t k = 1; k < n; k++) if (std::fabs(s.x[k] - mhz) < std::fabs(s.x[best] - mhz)) best = k;
        if (s.scope.listen(s.x[best] * 1e6, s.am)) s.listenMhz = s.x[best];
    }
    plt::EndPlot();
}
}  // namespace

void kscopeWindow(App& a) {
    if (!a.kscopeOpen) return;
    State& s = S();
    ImGui::SetNextWindowSize(ImVec2(640 * gUi, 0), ImGuiCond_Appearing);
    if (!ImGui::Begin(trw("Quansheng scope"), &a.kscopeOpen, ImGuiWindowFlags_NoCollapse)) { ImGui::End(); return; }
    ImGui::PushTextWrapPos(620 * gUi);
    ImGui::TextDisabled("%s", tr("A Quansheng UV-K1 or UV-K5 V3 with the KScope app on the F4HWN firmware sweeps a range and sends the level of each channel over its USB cable. Click the trace to make the radio listen there. Levels only: nothing is decoded."));
    ImGui::PopTextWrapPos();
    connectRow(s);
    rangeRow(s);
    if (!s.msg.empty()) ImGui::TextColored(pal::warnAmber(), "%s", s.msg.c_str());
    plotRow(s);
    ImGui::End();
}
