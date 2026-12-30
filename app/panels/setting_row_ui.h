// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Setting-row pieces shared by the Radio settings panel (radio_ui.cpp) and the transmit panel's driver settings (tx_control_ui.cpp):
// the widgets of a typed driver setting (bool, choice, number, text) and the background probe that learns a SoapySDR radio's ranges.
#pragma once
#include "../app.h"
#include "dect2/common/thread_name.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <format>
#include <map>
#include <mutex>
#include <set>
#include <string>

namespace settingui {

inline std::string numberText(double v) { return std::format("{:.6g}", v); }

inline int numberDecimals(const RadioSetting& r) { return r.step >= 1 ? 0 : r.step >= 0.1 ? 1 : r.step >= 0.01 ? 2 : 3; }

inline std::string numberFormat(const RadioSetting& r) {
    return std::format("%.{}f{}", numberDecimals(r), r.unit.empty() ? "" : " " + r.unit);
}

inline bool drawBool(const char* label, const std::string& cur, std::string& v) {
    bool on = cur == "1";
    if (!ImGui::Checkbox(label, &on)) return false;
    v = on ? "1" : "0";
    return true;
}

inline bool drawChoice(const char* id, const RadioSetting& r, const std::string& cur, std::string& v) {
    size_t at = 0;
    for (size_t i = 0; i < r.values.size(); i++) if (r.values[i] == cur) at = i;
    if (!ImGui::BeginCombo(id, at < r.names.size() ? r.names[at].c_str() : cur.c_str())) return false;
    bool changed = false;
    for (size_t i = 0; i < r.values.size(); i++)
        if (ImGui::Selectable(i < r.names.size() ? r.names[i].c_str() : r.values[i].c_str(), i == at) && i != at) {
            v = r.values[i];
            changed = true;
        }
    ImGui::EndCombo();
    return changed;
}

// Typed values are taken when the field is left (not at every key); returns true when the value changed.
inline bool finishNumberEdit(std::map<std::string, double>& editing, const std::string& key, const RadioSetting& r, const std::string& cur, std::string& v) {
    auto it = editing.find(key);
    if (it == editing.end() || ImGui::IsItemActive()) return false;
    double x = it->second;
    if (r.maxV > r.minV) x = std::min(r.maxV, std::max(r.minV, x));   // clamped only to the driver's own reported scale
    if (r.step >= 1) x = std::round(x);
    editing.erase(it);
    const std::string nv = numberText(x);
    if (nv == numberText(atof(cur.c_str()))) return false;
    v = nv;
    return true;
}

inline bool finishTextEdit(std::map<std::string, std::string>& editing, const std::string& key, const std::string& cur, std::string& v) {
    auto it = editing.find(key);
    if (it == editing.end() || ImGui::IsItemActive()) return false;
    const bool changed = it->second != cur;
    if (changed) v = it->second;
    editing.erase(it);
    return changed;
}

inline bool clearIfDefault(const RadioSetting& r, std::string& v, bool changed) {
    if (changed && (v == r.def || (r.type == RadioSetting::Number && numberText(atof(v.c_str())) == numberText(atof(r.def.c_str()))))) v.clear();
    return changed;
}

// A SoapySDR radio's ranges and settings are learned by opening it in the background, once while the controls are shown.
class SoapyProbe {
public:
    bool known(const std::string& key) {
        std::lock_guard<std::mutex> lk(mu_);
        return done_.count(key) > 0;
    }
    bool busy() const { return busy_.load(); }
    void clearTried() {
        std::lock_guard<std::mutex> lk(mu_);
        tried_.clear();
    }
    void start(const DeviceInfo& d, const std::string& key) {
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (busy_.load() || done_.count(key) || !tried_.insert(key).second) return;
            busy_ = true;
        }
        DeviceInfo copy = d;
        dect2::namedThread("onair-probe", [this, copy, key]() {
            if (probeSoapyRanges(copy)) {
                std::lock_guard<std::mutex> lk(mu_);
                done_.insert(key);
            }
            busy_ = false;
        }).detach();
    }
private:
    std::mutex mu_;
    std::set<std::string> done_, tried_;   // successful radios, and tried ones (cleared when the controls close or change radio)
    std::atomic<bool> busy_{false};
};

inline SoapyProbe& radioSoapyProbe() { static SoapyProbe probe; return probe; }
inline SoapyProbe& txSoapyProbe() { static SoapyProbe probe; return probe; }

} // namespace settingui
