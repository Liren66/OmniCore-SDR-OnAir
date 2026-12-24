// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A bookmark that opens a mode with its settings: the mode's own settings (state/mode_settings.h) go into the bookmark as options "set.<name>", and come
// back when it is recalled. The few modes whose settings live in the App (FM, TETRA, analogue TV) take part through the settings table (state/prefs.cpp).
#include "mode_bookmark.h"
#include "../state/mode_settings.h"
#include "../state/per_receiver.h"
#include "../state/receivers.h"

namespace {
const char* appPrefix(int family, bool fm) { return fm ? "fm" : family == 8 ? "atv" : family == 46 ? "tetra" : nullptr; }
bool ours(const std::string& k) { return k.compare(0, std::strlen(modeset::kOption), modeset::kOption) == 0; }

// settings a recall could not place yet: the screen or the tab that holds them has not been opened since the start. They wait, one receiver's apart from
// another's, until it is or the receiver leaves the mode
struct Wait { int family = -1; std::map<std::string, std::string> want; int frames = 0; unsigned stamp = 0; };
Wait& waiting(const App& a) { return perReceiver<Wait, kMaxReceivers>(a.rxId); }

bool place(App& a, std::map<std::string, std::string>& want) {
    bool changed = false;
    if (const char* p = appPrefix(a.family, a.fmMode)) changed = appSettingsApply(a, p, want);
    return !modeset::apply(a.family, plat::prefs(), want).empty() || changed;
}
}  // namespace

// The receiver is stopped: the mode's tick takes the settings in and sees the stop, so that it hands them to the receiver at the next start
void modeSettingsSettle(App& a) {
    if (const ModeUi* mu = modeUi(a.family)) if (mu->tick) { modeset::Scope s(a.family); mu->tick(a); }
}

std::map<std::string, std::string> modeSettingsOf(const App& a, int family, bool fm) {
    std::map<std::string, std::string> v = modeset::capture(family, plat::prefs()), o;
    if (const char* p = appPrefix(family, fm)) appSettingsCapture(a, p, v);
    for (const auto& kv : v) o[modeset::kOption + kv.first] = kv.second;
    return o;
}

int modeSettingsCount(const std::map<std::string, std::string>& options) {
    int n = 0;
    for (const auto& kv : options) n += ours(kv.first);
    return n;
}
void modeSettingsDrop(std::map<std::string, std::string>& options) {
    for (auto it = options.begin(); it != options.end();) it = ours(it->first) ? options.erase(it) : std::next(it);
}

bool modeSettingsRecall(App& a, const std::map<std::string, std::string>& options) {
    Wait& w = waiting(a);
    w = Wait();
    std::map<std::string, std::string> want;
    for (const auto& kv : options) if (ours(kv.first)) want[kv.first.substr(std::strlen(modeset::kOption))] = kv.second;
    if (want.empty()) return false;
    // the mode was not open yet since the start: its tick loads its settings, so that they are known before the radio opens
    if (!a.engine.running() && !modeset::registry().known(a.family)) modeSettingsSettle(a);
    const bool changed = place(a, want);
    if (!want.empty()) { w.family = a.family; w.want = std::move(want); w.frames = 30; w.stamp = modeset::registry().stamp(); }
    return changed;
}

void modeSettingsFrame(App& a) {
    Wait& w = waiting(a);
    if (w.want.empty()) return;
    if (a.family != w.family) { w = Wait(); return; }
    if (w.frames > 0) w.frames--;
    const unsigned stamp = modeset::registry().stamp();
    if (stamp == w.stamp) return;   // no screen has loaded since
    w.stamp = stamp;
    const bool changed = place(a, w.want), early = w.frames > 0;
    if (w.want.empty()) w = Wait();
    // read when the receiver starts. A tab opened much later only shows its settings: the radio is not interrupted for them
    if (changed && early && a.engine.running()) { a.engine.stop(); modeSettingsSettle(a); startReceiver(a); }
}
