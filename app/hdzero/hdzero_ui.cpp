// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero digital FPV video screens: the live picture with the values beside it, the status packet and the on-screen text rows the transmitter sends,
// the constellation below and the race channels on the right. Receive only. Tested with our own test signal only, no real transmitter yet.
#include "app.h"
#include "ui/steady_text.h"
#include "ui/ui_common.h"
#include "dect2/fpv/fpv_chan.h"
#include "dect2/hdzero/hdzero_live.h"
#include "dect2/hdzero/hdzero_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using dect2::HdzeroTelemetry;

struct State {
    int view = 0;        // 0 video, 1 status and text
    VideoTex video;
};
State S;

bool live(const App& a) { return a.rx.standard == 915; }   // the engine reports its standard code minus one (engine standard 916)

const char* idleText(const App& a) { return a.engine.running() ? tr("starting") : tr("stopped"); }

const char* stateText(int state) { return state == 2 ? tr("locked") : state == 1 ? tr("sample rate too low") : tr("searching"); }

std::string modeText(const HdzeroTelemetry& t) {
    if (t.state != 2 || t.mode.empty()) return "-";
    return t.mode + " " + (t.narrow ? tr("narrow") : tr("wide"));
}

void pullFrame(App& a) {
    if (!live(a)) return;
    if (auto f = a.engine.hdzero().frame(S.video.seq)) S.video.show(*f);
}

void picture(App& a, ImVec2 box) {
    const bool on = live(a);
    const HdzeroTelemetry& t = a.rx.hdzero;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos(), p1(p0.x + box.x, p0.y + box.y), at = ImGui::GetCursorPos();
    dl->AddRectFilled(p0, p1, IM_COL32_BLACK);
    if (S.video.has()) {
        S.video.draw(box);
        if (!on || !t.dataValid) dl->AddRectFilled(p0, p1, ImGui::GetColorU32(IM_COL32_BLACK, 0.6f));   // an old picture
    }
    const char* msg = nullptr;
    if (!on) msg = idleText(a);
    else if (t.state == 1) msg = tr("sample rate too low");
    else if (t.state == 0) msg = tr("no HDZero signal on this channel");
    else if (!S.video.has()) msg = tr("waiting for a picture");
    if (msg) {
        const ImVec2 ts = ImGui::CalcTextSize(msg);
        dl->AddText(ImVec2(p0.x + (box.x - ts.x) * 0.5f, p0.y + (box.y - ts.y) * 0.5f), ImGui::GetColorU32(pal::grey()), msg);
    }
    ImGui::SetCursorPos(at);
    ImGui::Dummy(box);
}

void values(App& a) {
    const bool on = live(a) && a.rx.hdzero.state == 2;
    const HdzeroTelemetry& t = a.rx.hdzero;
    kvRow(a, tr("state"), "%s", live(a) ? stateText(t.state) : idleText(a));
    kvRow(a, tr("mode"), "%s", live(a) ? modeText(t).c_str() : "-");
    char b[80] = "-";
    if (on) snprintf(b, sizeof b, "%.1f dB", t.snrDb);
    kvRow(a, "MER", "%s", b);
    snprintf(b, sizeof b, "-");
    if (on) snprintf(b, sizeof b, "%+.1f kHz", t.cfoHz / 1e3);
    kvRow(a, tr("offset"), "%s", b);
    kvRow(a, tr("whole pictures"), "%llu", (unsigned long long)t.blocksOk);
    kvRow(a, tr("damaged pictures"), "%llu", (unsigned long long)t.blocksBad);
    kvRow(a, tr("decoded pictures"), "%llu", (unsigned long long)t.decoded);
    kvRow(a, tr("dropped pictures"), "%llu", (unsigned long long)t.dropped);
}

void videoView(App& a) {
    const HdzeroTelemetry& t = a.rx.hdzero;
    const bool slow = live(a) && t.state == 1;
    steadyText("##hdzhint", 2, pal::warnAmber(), slow ? tr("The signal found is too wide for this sample rate: a wide HDZero signal needs 27 Msps or more, a narrow one 17 Msps or more. Choose a higher sample rate.") : "");
    const float W = ImGui::GetContentRegionAvail().x, H = std::max(80.f * gUi, ImGui::GetContentRegionAvail().y);
    if (W > 620 * gUi) {
        const float sw = std::max(230.f * gUi, std::min(W * 0.3f, 320.f * gUi));
        picture(a, ImVec2(W - sw - 8 * gUi, H));
        ImGui::SameLine(0, 8 * gUi);
        ImGui::BeginGroup();
        values(a);
        ImGui::EndGroup();
    } else {
        picture(a, ImVec2(W, H * 0.6f));
        values(a);
    }
}

void textView(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const HdzeroTelemetry& t = a.rx.hdzero;
    if (!t.haveStatus) ImGui::TextDisabled("%s", tr("no status packet received yet"));
    else {
        const dect2::hdzero::Status& s = t.status;
        kvRow(a, tr("flight controller"), "%s", s.controller.empty() ? "-" : s.controller.c_str());
        kvRow(a, tr("version"), "%d.%d.%d", s.version[0], s.version[1], s.version[2]);
        kvRow(a, tr("aspect"), "%s", s.aspect == 43 ? "4:3" : s.aspect == 169 ? "16:9" : "-");
        kvRow(a, tr("video format code"), "%d", s.format);
        kvRow(a, tr("camera code"), "%d", s.cameraId);
        kvRow(a, tr("font code"), "%d", s.font);
        kvRow(a, tr("controller lock"), "%d", s.controllerLock);
        kvRow(a, tr("temperature level"), "%d", s.temperatureLevel);
        kvRow(a, tr("packet counter"), "%d", s.counter);
    }
    ImGui::Spacing();
    ImGui::TextDisabled("%s", tr("On-screen text sent by the transmitter"));
    if (ImGui::BeginChild("##hdzosd", ImVec2(0, 0), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar)) {
        ImGui::PushFont(a.mono, 0);
        for (const auto& r : t.text) ImGui::Text("%2d  %s", r.row, dect2::hdzeroRowText(r).c_str());
        ImGui::PopFont();
        if (t.text.empty()) ImGui::TextDisabled("%s", tr("no text rows received yet"));
    }
    ImGui::EndChild();
}

void tab(App& a) {
    pullFrame(a);
    subNav("hdz", S.view, {tr("Video"), tr("Status and text")});
    if (S.view == 0) videoView(a);
    else textView(a);
}

// the usual 5.8 GHz race channels: R1 - R8, E1, F1, F2, F4 (band index in kFpvBands, channel 0 - 7)
constexpr struct { int band, ch; } kRace[] = {{4, 0}, {4, 1}, {4, 2}, {4, 3}, {4, 4}, {4, 5}, {4, 6}, {4, 7}, {2, 0}, {3, 0}, {3, 1}, {3, 3}};

void list(App& a) {
    for (const auto& c : kRace) {
        const double mhz = dect2::kFpvBands[c.band].mhz[c.ch];
        char b[40];
        snprintf(b, sizeof b, "%s  %.0f MHz", dect2::fpvChannelName(c.band, c.ch).c_str(), mhz);
        ImGui::PushFont(a.mono, 0);
        if (ImGui::Selectable(b, std::fabs(a.freqMhz - mhz) < 0.5)) tuneFreq(a, mhz);
        ImGui::PopFont();
    }
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const HdzeroTelemetry& t = a.rx.hdzero;
    values(a);
    kvRow(a, tr("input"), "%.3f Msps", t.inputRate / 1e6);
    kvRow(a, tr("level"), "%.1f dBFS", t.levelDb);
    kvRow(a, tr("clock error"), "%+.1f ppm", t.clockPpm);
    kvRow(a, tr("spectrum"), "%s", t.swapped ? tr("swapped") : tr("normal"));
    kvRow(a, tr("level ratio"), "%d", t.levelRatio);
    kvRow(a, tr("symbols"), "%llu, %llu %s", (unsigned long long)t.symbols, (unsigned long long)t.lostSymbols, tr("lost"));
    kvRow(a, tr("damaged packets"), "%llu", (unsigned long long)t.badPackets);
    ImGui::Spacing();
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Receive only. Tested with our own test signal only, no real HDZero transmitter yet."));
    ImGui::PopTextWrapPos();
}

void panels(App& a) {
    const float H = ImGui::GetContentRegionAvail().y;
    const float sz = std::max(50.f, H - ImGui::GetTextLineHeightWithSpacing() - 6);
    ImGui::BeginGroup();
    captionFit(sz, "Constellation");
    scatter("##hdzc", live(a) ? a.rx.hdzero.constellation : std::vector<cf32>(), ImVec2(sz, sz), 1.6, pal::accent(0.45f));
    ImGui::EndGroup();
}

void synth(App&, bool&) {
    ImGui::TextDisabled("%s", tr("Test signal: a moving picture, a status packet and two rows of text"));
}

void status(App& a) {
    const bool on = live(a);
    const HdzeroTelemetry& t = a.rx.hdzero;
    StatusPanel panel;
    statusIqLamp(a);
    lamp(tr("Signal"), !on ? 0 : t.state == 2 ? 1 : t.state == 1 ? 2 : 0); flowNext(10 * gUi);
    lamp(tr("Pictures"), !on || t.state != 2 ? 0 : t.dataValid ? 1 : 2);
    statusState(a, on, [&] { return std::string(dect2::hdzeroSummary(t)); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = "HDZero";
    if (live(a)) l2 = dect2::hdzeroSummary(a.rx.hdzero);
}

} // namespace

extern const ModeUi kHdzeroUi;
const ModeUi kHdzeroUi = {
    .sideTitle = "CHANNELS",
    .tabName = "Video",
    .tabIcon = Ic::Tv,
    .tab = tab,
    .receiver = receiver,
    .list = list,
    .panels = panels,
    .status = status,
    .summary = summary,
    .synth = synth,
};
