// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Full control over transmitting (docs/TX-CONTROL-3.8.md), the parts of the Advanced block that belong to the radio and the clock rather than to the
// signal: the analogue filter and the gain stages, the per-radio TX calibration (frequency correction, IQ balance, carrier leak, power vs gain table), the
// predicted output power, and the schedule (start at a time, repeat). The owner's TX rules hold throughout: every value is sent as typed (clamped only to the
// radio's own reported scale), a value outside the radio's range is a note, never a refusal; the operator's Start is the decision.
#include "dect2/common/str.h"
#include "tx_state.h"
#include "setting_row_ui.h"
#include "../platform/platform.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <span>
#include <string_view>

using namespace txui;

namespace {

// OnAir's own texts for driver transmit settings (core/src/source/source_soapy.cpp, soapy_logic.h) come through tr() when drawn; listed
// here as templates (%s = the value that follows) so the catalogs carry them and test_i18n scans them.
[[maybe_unused]] const char* const kTxSettingTexts[] = {
    N_("A transmit setting of the radio's SoapySDR driver (%s)."),
    N_("%s (SoapySDR driver setting %s, device-wide)"),
    N_("%s (SoapySDR driver setting %s, transmit)"),
    N_("Low-noise amplifier"), N_("Variable-gain amplifier"), N_("Transimpedance amplifier"),
    N_("Programmable-gain amplifier"), N_("RF amplifier"), N_("RF gain"), N_("IF gain"),
    N_("Baseband gain"), N_("Mixer gain"), N_("Attenuator"), N_("IF gain reduction"),
    N_("RF gain reduction (LNA state)"), N_("LNA gain"), N_("Tuner gain"), N_("Output pad"),
    N_("Intermediate amplifier"), N_("Gain stage"), N_("Antenna"),
    N_("One transmit gain element of the radio's driver (%s), in dB. Set by hand it is written after the overall gain, overriding what the overall gain gives this stage; the other stages still follow the overall gain. Sent to the driver on Start and on a retune."),
    N_("The transmit antenna output of the radio, as its SoapySDR driver lists it. Sent to the driver on Start and on a retune."),
};

std::string radioPrefKey(std::string_view prefix, std::string_view radioKey) {
    std::string k{prefix};
    for (const char c : radioKey) k += (std::isalnum((unsigned char)c) || c == '.' || c == '-') ? c : '_';
    return k;
}

std::string calPrefKey(const std::string& radioKey) { return radioPrefKey("tx.cal.", radioKey); }
std::string txSetPrefKey(const std::string& radioKey) { return radioPrefKey("tx.sets.", radioKey); }

std::map<std::string, std::string> loadTxSettings(const std::string& radioKey) {
    if (radioKey.empty()) return {};
    return txSetFromText(plat::basePrefs().getS(txSetPrefKey(radioKey).c_str(), ""));
}

double nowUtc() { return (double)time(nullptr); }

std::string utcText(double t) {
    const time_t tt = (time_t)t;
    struct tm g{};
#ifdef _WIN32
    gmtime_s(&g, &tt);
#else
    gmtime_r(&tt, &g);
#endif
    char b[32];
    strftime(b, sizeof b, "%H:%M:%S UTC", &g);
    return b;
}

float labelWidth() { return std::max(140.f * gUi, ImGui::GetContentRegionAvail().x * 0.42f); }

void rowLabel(const char* label, const char* tip) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    if (tip && ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(320 * gUi);
        ImGui::TextUnformatted(tip);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
    ImGui::SameLine(labelWidth());
    ImGui::SetNextItemWidth(-1);
}

// A translated template with its printf-style placeholders ("%s", "%d", "%.2f", ...) filled in order with already
// formatted arguments; the translated text itself is never used as a printf format.
std::string fillTemplate(const char* fmt, std::span<const std::string> args, const std::string& fallback) {
    if (!fmt || !*fmt) return fallback;
    std::string s = tr(fmt);
    size_t pos = 0, next = 0;
    while (next < args.size()) {
        const size_t p = s.find('%', pos);
        if (p == std::string::npos) break;
        if (p + 1 < s.size() && s[p + 1] == '%') { pos = p + 2; continue; }
        size_t end = p + 1;
        while (end < s.size() && std::strchr("diouxXeEfFgGaAcsp", s[end]) == nullptr) ++end;
        if (end >= s.size()) break;
        const std::string& arg = args[next++];
        s.replace(p, end - p + 1, arg);
        pos = p + arg.size();
    }
    return s;
}

template <class... Args>
std::string trFormat(const char* fmt, const Args&... args) {
    const std::string values[] = {std::string(args)...};
    return fillTemplate(fmt, std::span<const std::string>(values, sizeof...(Args)), {});
}
std::string settingLabel(const RadioSetting& r) {
    if (r.labelKey.empty()) return r.label;
    return tr(r.labelKey.c_str()) + r.labelSuffix;
}
std::string settingHelp(const RadioSetting& r) { return fillTemplate(r.helpFmt.c_str(), r.helpArgs, r.help); }

// One typed driver setting of the radio (a bool, a choice, a number or free text), in the same layout as the other rows of the panel.
// `v` is the value in TxUi::txSettings: empty means unset (the driver's own default, r.def, is shown); true when it changed (the new value in v).
// A value equal to the default is kept: the radio may be left at another one, and a gain stage at 0 is not one that follows the level.
bool txSettingRow(const RadioSetting& r, std::string& v, const std::string& id) {
    const std::string cur = v.empty() ? r.def : v;
    const std::string editKey = id + "|" + r.key;
    const std::string label = settingLabel(r), help = settingHelp(r);
    bool changed = false;
    ImGui::PushID(r.key.c_str());
    switch (r.type) {
    case RadioSetting::Bool:
        rowLabel(label.c_str(), help.c_str());
        changed = settingui::drawBool("##txset", cur, v);
        break;
    case RadioSetting::Choice:
        rowLabel(label.c_str(), help.c_str());
        changed = settingui::drawChoice("##txset", r, cur, v);
        break;
    case RadioSetting::Number: {
        const bool stage = settingui::isTxStage(r);
        if (stage && v.empty()) {   // a text field: a number field cannot tell a typed 0 from none
            static std::map<std::string, std::string> typed;
            rowLabel(label.c_str(), help.c_str());
            char buf[64];
            const auto t = typed.find(editKey);
            snprintf(buf, sizeof buf, "%s", t != typed.end() ? t->second.c_str() : "");
            if (ImGui::InputTextWithHint("##txstage", tr("follows level"), buf, sizeof buf)) typed[editKey] = buf;
            std::string text;
            if (settingui::finishTextEdit(typed, editKey, "", text)) changed = settingui::takeStageText(r, text, v);
            break;
        }
        // typed values are taken when the field is left (not at every key); the step buttons take effect at once
        static std::map<std::string, double> editing;
        auto it = editing.find(editKey);
        double val = it != editing.end() ? it->second : atof(cur.c_str());
        rowLabel(label.c_str(), help.c_str());
        const char* follow = tr("Follow level");
        if (stage) ImGui::SetNextItemWidth(-(ImGui::CalcTextSize(follow).x + 2 * ImGui::GetStyle().FramePadding.x + ImGui::GetStyle().ItemSpacing.x));
        const std::string fmt = settingui::numberFormat(r);
        if (ImGui::InputDouble("##txset", &val, r.step > 0 ? r.step : 0.0, r.step > 0 ? r.step * 10 : 0.0, fmt.c_str())) editing[editKey] = val;
        changed = settingui::finishNumberEdit(editing, editKey, r, v, v);
        if (stage) {
            ImGui::SameLine();
            if (ImGui::SmallButton(follow)) { editing.erase(editKey); v.clear(); changed = true; }
        }
        break;
    }
    case RadioSetting::Text: {
        // typed text is taken when the field is left (not at every key)
        static std::map<std::string, std::string> editing;
        auto it = editing.find(editKey);
        const std::string shown = it != editing.end() ? it->second : cur;
        rowLabel(label.c_str(), help.c_str());
        std::string buf = shown.substr(0, 511);
        buf.resize(512);
        if (ImGui::InputText("##txset", buf.data(), buf.size(), r.secret ? ImGuiInputTextFlags_Password : 0)) editing[editKey] = buf.c_str();
        changed = settingui::finishTextEdit(editing, editKey, cur, v);
        break;
    }
    }
    ImGui::PopID();
    return changed;
}

TxSchedule scheduleOf(const TxUi& s) {
    TxSchedule sc;
    if (s.schedAt[0]) sc.startUtc = txParseUtcTime(s.schedAt, nowUtc());
    if (sc.startUtc < 0) sc.startUtc = 0;
    sc.everySec = std::max(0.0, s.schedEverySec);
    sc.count = std::max(0, s.schedCount);
    return sc;
}

void saveControl(const TxUi& s) {
    plat::Prefs& p = plat::basePrefs();
    p.setD("tx.filterKhz", s.filterKhz);
    p.setS("tx.stageGains", s.stageGains);
    p.setS("tx.schedAt", s.schedAt);
    p.setD("tx.schedEvery", s.schedEverySec);
    p.setI("tx.schedCount", s.schedCount);
}

} // namespace

namespace txui {

TxCalibration calibrationFor(const std::string& radioKey) {
    if (radioKey.empty()) return {};
    return txCalFromString(plat::basePrefs().getS(calPrefKey(radioKey).c_str(), ""));
}

void saveCalibration(const std::string& radioKey, const TxCalibration& c) {
    if (radioKey.empty()) return;
    plat::basePrefs().setS(calPrefKey(radioKey).c_str(), c.empty() ? std::string() : txCalToString(c));
}

void loadControlPrefs(TxUi& s) {
    if (s.radioLoaded) return;
    s.radioLoaded = true;
    plat::Prefs& p = plat::basePrefs();
    s.filterKhz = std::max(0.0, p.getD("tx.filterKhz", 0));
    snprintf(s.stageGains, sizeof s.stageGains, "%s", p.getS("tx.stageGains", "").c_str());
    snprintf(s.schedAt, sizeof s.schedAt, "%s", p.getS("tx.schedAt", "").c_str());
    s.schedEverySec = std::max(0.0, p.getD("tx.schedEvery", 0));
    s.schedCount = std::max(0, (int)p.getI("tx.schedCount", 0));
    s.targetDbm = p.getD("tx.targetDbm", 10);
}

void resetControl(TxUi& s) {
    s.filterKhz = 0;
    s.stageGains[0] = 0;
    s.schedAt[0] = 0;
    s.schedEverySec = 0;
    s.schedCount = 0;
    s.schedArmed = false;
    s.txSettings.clear();
    if (!s.radioKey.empty()) plat::basePrefs().setS(txSetPrefKey(s.radioKey).c_str(), "");
    saveControl(s);
}

// the radio's choices and its calibration into a request. An IQ file is not a radio: its mixer needs no correction and it has no filter or gain stages.
void controlApply(const TxUi& s, TxRequest& r) {
    if (s.destKind != 0) return;
    if (s.filterKhz > 0) r.tune.bandwidthHz = s.filterKhz * 1e3;
    if (s.stageGains[0]) txParseStageGains(s.stageGains, r.tune.radio);
    // the typed driver transmit settings and gain stages of this radio come after the free-text stages, so the typed ones win on a shared stage
    const std::map<std::string, std::string> sets = s.txSettingsFor == s.radioKey ? s.txSettings : loadTxSettings(s.radioKey);
    for (const auto& kv : sets) if (!kv.first.empty() && !kv.second.empty()) r.tune.radio[kv.first] = kv.second;
    txApplyCalibration(calibrationFor(s.radioKey), r);   // a test (no RF) shows what the radio would be sent, its correction included
}

// this radio's typed driver settings (saved per radio)
static void loadRadioSettings(TxUi& s) {
    if (s.txSettingsFor == s.radioKey) return;
    s.txSettingsFor = s.radioKey;
    s.txSettings = loadTxSettings(s.radioKey);
}

std::string pinnedStages(TxUi& s, const DeviceInfo* radio) {
    if (s.destKind != 0 || !radio || !radio->isGeneric()) return {};
    loadControlPrefs(s);
    loadRadioSettings(s);
    TxRequest r;
    controlApply(s, r);   // the same stages Start sends
    return txStageGainsText(r.tune.radio);
}

void radioControlPanel(App& a, TxUi& s, const DeviceInfo* radio, bool running) {
    loadControlPrefs(s);
    loadRadioSettings(s);
    if (radio && radio->kind == DeviceInfo::Soapy && !noRadio(s)) {   // the driver's settings are known once the radio was opened
        if (auto it = std::ranges::find_if(a.devices, [&](const DeviceInfo& d) { return &d == radio; }); it != a.devices.end()) soapyLearnRanges(*it);
    }
    bool ch = false, setsCh = false;
    ImGui::BeginDisabled(running);
    {
        bool autoBw = s.filterKhz <= 0;
        rowLabel(tr("Radio filter"), tr("The radio's analogue filter in front of its transmit converter. Automatic follows the sample rate (about 95 percent of it; the HackRF picks its own nearest width). A width is sent to the driver as typed; the driver takes its nearest."));
        if (ImGui::Checkbox(tr("Automatic##txbw"), &autoBw)) { s.filterKhz = autoBw ? 0 : 1750; ch = true; }
        if (!autoBw) {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##txbwk", &s.filterKhz, 0, 0, "%.1f kHz")) { if (!(s.filterKhz > 0)) s.filterKhz = 1; ch = true; }
        }
    }
    const bool generic = radio && radio->isGeneric();
    if (generic) {
        if (!radio->txSettings.empty()) {   // every TX setting and gain stage the driver exports, with the field that fits its type
            ImGui::Spacing();
            ImGui::TextDisabled("%s", tr("Driver transmit settings"));
            for (const RadioSetting& r : radio->txSettings) {
                auto it = s.txSettings.find(r.key);
                std::string v = it != s.txSettings.end() ? it->second : std::string();
                if (!txSettingRow(r, v, s.radioKey)) continue;
                if (v.empty()) s.txSettings.erase(r.key); else s.txSettings[r.key] = v;
                setsCh = true;
            }
        } else if (radio->kind == DeviceInfo::Soapy) {
            settingui::SoapyProbe& probe = settingui::txSoapyProbe();
            const std::string key = s.radioKey.empty() ? radio->name : s.radioKey;
            const bool known = probe.known(key);
            // reading them opens the radio, so only when asked
            ImGui::BeginDisabled(s.dryRun || probe.busy());
            if (ImGui::Button(tr("Read settings"))) { probe.clearTried(); probe.start(*radio, key); }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Opens the radio for a moment to read which settings its driver has. Nothing is transmitted."));
            if (probe.busy()) ImGui::TextDisabled("%s", tr("Loading driver settings..."));
            else if (known) ImGui::TextDisabled("%s", tr("This driver lists no transmit settings of its own."));
            else ImGui::TextDisabled("%s", tr("The driver's own transmit settings show up here once this radio has been opened once."));
        }
        rowLabel(tr("Gain stages"), tr("SoapySDR radios (LimeSDR, bladeRF, USRP, XTRX, ...): set a transmit gain stage by its driver name after the overall gain, for example PAD=40, IAMP=0. Each is clamped only to the range the driver reports for it; a name the driver does not list is sent anyway and the log says so. Empty: the overall gain only."));
        if (ImGui::InputTextWithHint("##txstages", "PAD=40, IAMP=0", s.stageGains, sizeof s.stageGains)) ch = true;
        std::map<std::string, std::string> probe;
        if (s.stageGains[0] && !txParseStageGains(s.stageGains, probe)) banner(Note::Warn, tr("Write the stages as name=number, separated by commas. Until then the overall gain alone is used."));
    }
    ImGui::EndDisabled();
    if (ch) saveControl(s);
    if (setsCh && !s.radioKey.empty()) plat::basePrefs().setS(txSetPrefKey(s.radioKey).c_str(), txSetText(s.txSettings));
}

void schedulePanel(TxUi& s, bool running) {
    loadControlPrefs(s);
    bool ch = false;
    ImGui::BeginDisabled(running || s.schedArmed);
    rowLabel(tr("Start at (UTC)"), tr("HH:MM or HH:MM:SS in UTC: Start waits until then (the next such time). Empty: Start sends at once."));
    if (ImGui::InputTextWithHint("##txschedat", tr("now"), s.schedAt, sizeof s.schedAt)) ch = true;
    if (s.schedAt[0] && txParseUtcTime(s.schedAt, nowUtc()) < 0) banner(Note::Warn, tr("Not a time: write HH:MM or HH:MM:SS (UTC). Until then Start sends at once."));
    rowLabel(tr("Repeat every"), tr("After a transmission has ended by itself (one pass, the timeout timer, a finite message) it is sent again this many seconds after the last start. 0: once."));
    if (ImGui::InputDouble("##txschedev", &s.schedEverySec, 0, 0, "%.0f s")) { s.schedEverySec = std::max(0.0, s.schedEverySec); ch = true; }
    if (s.schedEverySec > 0) {
        rowLabel(tr("Times in all"), tr("How many transmissions the schedule makes, the first included. 0: until Stop is pressed."));
        if (ImGui::InputInt("##txschedn", &s.schedCount, 0, 0)) { s.schedCount = std::max(0, s.schedCount); ch = true; }
        const auto tot = s.pv.find("tx.totSec");
        if (s.loop && (tot == s.pv.end() || tot->second <= 0)) ImGui::TextDisabled("%s", tr("A repeat needs an end: turn off Repeat until stopped, or set the timeout timer."));
    }
    ImGui::EndDisabled();
    if (ch) saveControl(s);
}

void scheduleStatus(TxUi& s) {
    if (s.schedArmed && !s.session.running()) {
        if (s.schedNext >= 0) {
            const std::string text = trFormat(N_("Scheduled: next start %s (%d sent so far)"), utcText(s.schedNext), std::to_string(s.schedDone));
            banner(Note::Info, text.c_str());
        } else banner(Note::Info, tr("Scheduled"));
        if (ImGui::Button(tr("Cancel the schedule"))) { s.schedArmed = false; s.schedNext = -1; }
    }
}

bool scheduleConfigured(const TxUi& s) { return scheduleOf(s).active() && !s.pttHold; }

void scheduleArm(TxUi& s) {
    s.schedArmed = true;
    s.schedDone = 0;
    s.schedLast = 0;
    s.schedNext = txScheduleNext(scheduleOf(s), nowUtc(), 0, 0);
}

void scheduleTick(App& a, TxUi& s) {
    if (!s.schedArmed && !s.schedRunning) return;
    const bool running = s.session.running();
    if (s.schedRunning && !running) {   // a scheduled transmission has ended
        s.schedRunning = false;
        const TxSession::Stats st = s.session.stats();
        if (!s.schedArmed) return;
        if (st.failed) { s.schedArmed = false; return; }
        s.schedDone++;
        s.schedNext = txScheduleNext(scheduleOf(s), nowUtc(), s.schedLast, s.schedDone);
        if (s.schedNext < 0) { s.schedArmed = false; a.engine.log("transmit: the schedule is complete (" + std::to_string(s.schedDone) + " sent)"); }
        return;
    }
    if (!s.schedArmed || running || s.pendingStart || s.schedNext < 0 || nowUtc() < s.schedNext) return;
    int conflict = 0;
    const TxModeSpec* mode = txModeById(s.modeId);
    const DeviceInfo* radio = bindRadio(a, s, conflict);
    if (!canStart(a, s, radio, conflict, mode)) {
        s.error = tr("The scheduled transmission could not start: the radio is not free. The schedule is cancelled.");
        s.schedArmed = false;
        return;
    }
    s.schedLast = nowUtc();
    if (startTx(a, s, radio, mode, false)) s.schedRunning = true;
    else s.schedArmed = false;   // startTx has put the reason in s.error
}

void calibrationPanel(App& a, TxUi& s, const DeviceInfo* radio, bool running) {
    if (!radio || s.destKind != 0) { ImGui::TextDisabled("%s", tr("The calibration belongs to a radio: choose the transmit radio first.")); return; }
    TxCalibration c = calibrationFor(s.radioKey);
    bool ch = false;
    ImGui::TextDisabled(tr("Saved for %s. Applied to every transmission on this radio."), txRadioLabel(*radio).c_str());
    ImGui::BeginDisabled(running);
    rowLabel(tr("Frequency correction"), tr("The transmitter's clock error in parts per million, positive when it runs fast (the signal then goes out above the frequency asked for). Measure it with a known receiver or a frequency counter."));
    if (ImGui::InputDouble("##calppm", &c.ppm, 0.1, 1, "%.2f ppm")) ch = true;
    {
        const DeviceInfo* rxDev = a.devIdx >= 0 && a.devIdx < (int)a.devices.size() ? &a.devices[(size_t)a.devIdx] : nullptr;
        const bool same = rxDev && deviceClaimKey(*rxDev) == s.radioKey;
        const auto it = a.tune.radio.find("ppm");
        const double rxPpm = it != a.tune.radio.end() ? atof(it->second.c_str()) : 0;
        ImGui::BeginDisabled(!same || rxPpm == 0);
        const std::string lab = trFormat(N_("Use the receiver's %.2f ppm"), dect2::str::number("%.2f", rxPpm));
        if (ImGui::SmallButton(lab.c_str())) { c.ppm = rxPpm; ch = true; }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("The receiver's correction of this same radio (its crystal is shared by both directions). Only offered when the receiver uses this radio and has a correction."));
    }
    rowLabel(tr("Frequency offset"), tr("A fixed number of hertz added to what the radio is told, for a radio or converter that radiates a set amount off."));
    if (ImGui::InputDouble("##calhz", &c.offsetHz, 1, 100, "%.1f Hz")) ch = true;
    rowLabel(tr("I/Q gain balance"), tr("Evens out the I and Q paths of the radio's mixer. Adjust for the smallest mirror image of a test tone (it shows on the other side of the centre)."));
    { float v = (float)c.iqGainDb; if (ImGui::SliderFloat("##caliqg", &v, -2, 2, "%.3f dB")) { c.iqGainDb = v; ch = true; } }
    rowLabel(tr("I/Q phase balance"), tr("Corrects the phase between I and Q. Adjust with the gain balance for the smallest mirror image."));
    { float v = (float)c.iqPhaseDeg; if (ImGui::SliderFloat("##caliqp", &v, -10, 10, "%.2f deg")) { c.iqPhaseDeg = v; ch = true; } }
    rowLabel(tr("Carrier leak I"), tr("A small DC added to I. With Q, cancels the carrier the radio leaks at its centre: adjust for the smallest spike at the centre frequency."));
    { float v = (float)c.dcI; if (ImGui::SliderFloat("##caldci", &v, -0.1f, 0.1f, "%.4f")) { c.dcI = v; ch = true; } }
    rowLabel(tr("Carrier leak Q"), tr("A small DC added to Q (see Carrier leak I)."));
    { float v = (float)c.dcQ; if (ImGui::SliderFloat("##caldcq", &v, -0.1f, 0.1f, "%.4f")) { c.dcQ = v; ch = true; } }
    ImGui::TextDisabled("%s", tr("Tip: use Carrier tune and a receiver (or the preview of a test) to watch the mirror image and the centre while you adjust."));

    // the power table
    ImGui::Spacing();
    ImGui::TextUnformatted(tr("Output power at the gain settings (measured with Carrier tune)"));
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Send Carrier tune (a full-scale carrier) into a power meter or a calibrated receiver and write down what it reads at a few gain settings. OnAir SDR then shows the predicted output power of every signal (moved by its own level) and can set the level for a power you type. It never limits the power."));
    int del = -1;
    for (size_t i = 0; i < c.power.size(); i++) {
        ImGui::PushID((int)i);
        TxPowerPoint& p = c.power[i];
        float g = (float)p.gainDb, d = (float)p.dbm;
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::InputFloat("##g", &g, 0, 0, "%.1f dB gain")) { p.gainDb = g; ch = true; }
        ImGui::SameLine();
        if (radio->kind == DeviceInfo::HackRF) { if (ImGui::Checkbox(tr("amp"), &p.amp)) ch = true; ImGui::SameLine(); }
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::InputFloat("##d", &d, 0, 0, "%.1f dBm")) { p.dbm = d; ch = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("remove"))) del = (int)i;
        ImGui::PopID();
    }
    if (del >= 0) { c.power.erase(c.power.begin() + del); ch = true; }
    if (ImGui::SmallButton(tr("Add the current level"))) {
        const double guess = txCalPowerDbm(c, s.gainDb, s.ampOn);   // the table's prediction as a starting value; the meter's reading replaces it
        c.power.push_back({s.gainDb, s.ampOn, std::isfinite(guess) ? guess : 0});
        ch = true;
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Adds a row at the present output level; type what the meter reads next to it."));
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Clear the calibration"))) { c = TxCalibration(); ch = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forgets this radio's correction and power table."));
    ImGui::EndDisabled();
    if (ch) saveCalibration(s.radioKey, c);
}

void powerReadout(TxUi& s, const DeviceInfo* radio) {
    if (!radio || s.destKind != 0) return;
    loadControlPrefs(s);
    const TxCalibration c = calibrationFor(s.radioKey);
    const double p = txCalPowerDbm(c, s.gainDb, s.ampOn);
    if (!std::isfinite(p)) return;
    const double mw = std::pow(10.0, p / 10.0);
    const std::string text = mw >= 1000
        ? trFormat(N_("a full-scale carrier at this level: about %.1f dBm (%.2f W), from this radio's power table"),
                   dect2::str::number("%.1f", p), dect2::str::number("%.2f", mw / 1000))
        : trFormat(N_("a full-scale carrier at this level: about %.1f dBm (%.3g mW), from this radio's power table"),
                   dect2::str::number("%.1f", p), dect2::str::number("%.3g", mw));
    ImGui::TextDisabled("%s", text.c_str());
    ImGui::SetNextItemWidth(110 * gUi);
    if (ImGui::InputDouble("##txtarget", &s.targetDbm, 0, 0, "%.1f dBm")) plat::basePrefs().setD("tx.targetDbm", s.targetDbm);
    ImGui::SameLine();
    if (ImGui::Button(tr("Set the level for this power"))) {
        const double g = txCalGainForDbm(c, s.targetDbm, s.ampOn);
        if (std::isfinite(g)) {
            s.gainDb = (float)g;
            s.gainSet = true;
            const bool hasRange = radio->txGainMaxDb > radio->txGainMinDb;
            if (hasRange && (g < radio->txGainMinDb || g > radio->txGainMaxDb)) {
                s.info = trFormat(N_("%.1f dB is outside this radio's gain scale (%.1f to %.1f dB); the radio will hold it at its own limit."),
                                  dect2::str::number("%.1f", g), dect2::str::number("%.1f", radio->txGainMinDb), dect2::str::number("%.1f", radio->txGainMaxDb));
            }
        }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Works out the gain from the measured table. It is a prediction: check it with a meter."));
}

} // namespace txui
