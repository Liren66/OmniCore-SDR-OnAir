// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #1000: undo and redo of what the user changes on the receiver: the frequency, the mode and this receiver's own settings (the saved keys of
// state/prefs.cpp). Pure logic, no ImGui and no engine: the app (state/undo_ui.cpp) hands it a snapshot a few times a second and applies the
// state undo() or redo() gives back. A run of changes close together (a drag of the dial, a slider, the wheel) becomes one step once things rest
// for settleSec; a change that is taken back before then is no step at all. tests/app/test_undo_history.cpp drives it.
#pragma once
#include <cmath>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace undohist {

struct State {
    int family = -1, sub = 0;                        // the mode (App::family, App::sub)
    double freqMhz = 0;
    std::map<std::string, std::string> settings;     // saved key -> value as text
};

enum Change : unsigned { None = 0, Freq = 1, Mode = 2, Settings = 4 };

// What differs from a to b (a frequency within 1 Hz is the same).
inline unsigned diff(const State& a, const State& b) {
    unsigned c = None;
    if (std::fabs(a.freqMhz - b.freqMhz) * 1e6 >= 1.0) c |= Freq;
    if (a.family != b.family || a.sub != b.sub) c |= Mode;
    if (a.settings != b.settings) c |= Settings;
    return c;
}
// The settings keys that differ from a to b, sorted (for the menu's tooltip).
inline std::vector<std::string> changedKeys(const State& a, const State& b) {
    std::vector<std::string> v;
    for (const auto& kv : a.settings) { auto it = b.settings.find(kv.first); if (it == b.settings.end() || it->second != kv.second) v.push_back(kv.first); }
    for (const auto& kv : b.settings) if (!a.settings.count(kv.first)) v.push_back(kv.first);
    return v;
}

class History {
public:
    size_t cap = 100;          // steps kept each way
    double settleSec = 0.8;    // changes this close together are one step
    double quietSec = 1.5;     // after an undo or redo the app settles (a mode switch restarts the radio): what it settles to is not a new step

    // A snapshot of now. The first one is the starting point.
    void observe(const State& s, double now) {
        if (!have_) { base_ = s; have_ = true; return; }
        if (now < quietUntil_) { base_ = s; pending_ = false; return; }
        if (diff(s, base_) == None) { pending_ = false; return; }
        if (!pending_ || diff(s, last_) != None) { pending_ = true; last_ = s; lastT_ = now; return; }
        if (now - lastT_ >= settleSec) commit(s);
    }
    bool canUndo(const State& cur) const { return !undo_.empty() || (have_ && diff(cur, base_) != None); }
    bool canRedo(const State& cur) const { return !redo_.empty() && (!have_ || diff(cur, base_) == None); }
    // The state to go back to (out) and true; false when there is nothing to undo. A change still settling counts as the last step.
    bool undo(const State& cur, double now, State& out) {
        if (!have_) return false;
        if (diff(cur, base_) != None) commit(cur);
        if (undo_.empty()) return false;
        redo_.push_back(base_);
        out = undo_.back(); undo_.pop_back();
        base_ = out; pending_ = false; quietUntil_ = now + quietSec;
        return true;
    }
    // The state an undo left (out) and true; false when there is nothing to redo, or a new change was made since the undo (it drops the redo steps).
    bool redo(const State& cur, double now, State& out) {
        if (!have_) return false;
        if (diff(cur, base_) != None) { commit(cur); return false; }
        if (redo_.empty()) return false;
        undo_.push_back(base_);
        out = redo_.back(); redo_.pop_back();
        base_ = out; pending_ = false; quietUntil_ = now + quietSec;
        return true;
    }
    // Where the next undo / redo would go (nullptr: none), for the menu entries.
    const State* undoTarget() const { return undo_.empty() ? (have_ ? &base_ : nullptr) : &undo_.back(); }
    const State* redoTarget() const { return redo_.empty() ? nullptr : &redo_.back(); }
    const State* current() const { return have_ ? &base_ : nullptr; }
    size_t undoSteps() const { return undo_.size(); }
    size_t redoSteps() const { return redo_.size(); }
    void clear() { undo_.clear(); redo_.clear(); have_ = pending_ = false; quietUntil_ = -1; }

private:
    bool have_ = false, pending_ = false;
    State base_, last_;
    double lastT_ = 0, quietUntil_ = -1;
    std::vector<State> undo_, redo_;
    void commit(const State& s) {
        undo_.push_back(base_);
        if (undo_.size() > cap) undo_.erase(undo_.begin(), undo_.begin() + (std::ptrdiff_t)(undo_.size() - cap));
        redo_.clear();
        base_ = s; pending_ = false;
    }
};

}  // namespace undohist
