// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a mode's own settings are, for a bookmark that opens a mode with its settings (app/memory/mode_bookmark.cpp).
//
// Every mode screen loads its saved settings once, in one place. That place says so with a Load:
//     modeset::Load once(S.loaded);
//     if (!once) return;
// Reads of the settings store while the Load lives are written down as this mode's settings (name, type, default). A bookmark then keeps their values,
// and a recall writes them back and clears the flag, so the screen loads them again as it does at a start. Nothing else can be written by a bookmark:
// a list of bookmarks from somebody else can only set what the open mode itself reads, and never what allowed() refuses (credentials, positions,
// addresses, whatever sends data out, starts by itself, writes files or answers a question to the user, and how a screen looks). No ImGui and no App: tests/app/test_mode_settings.cpp drives it directly.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace modeset {

constexpr const char* kOption = "set.";   // the prefix of these settings among a bookmark's options

struct Key { char type = 0; double num = 0; std::string str; };   // type: 'b', 'i', 'd' or 's'; the default it was read with

// Text settings are lists and names of the user as often as they are settings: only these are kept
inline bool textAllowed(const char* k) {
    static const char* const t[] = {"wsBand", "zwRegion", "acarsChans", "hfdlChans", "vdl2Chans", "mvScanList", "mvListen", "airChans", "pskdSync", "inmsatSat", "aleNets"};
    for (const char* x : t) if (!std::strcmp(k, x)) return true;
    const std::string s = k;   // the channel voice services: chv.<service>.scanList, .listen
    const auto ends = [&](const std::string& e) { return s.size() > e.size() && s.compare(s.size() - e.size(), e.size(), e) == 0; };
    return s.compare(0, 4, "chv.") == 0 && (ends(".scanList") || ends(".listen"));
}
inline bool allowed(const char* k, char type) {
    if (type == 's') return textAllowed(k);
    std::string s;
    for (const char* p = k; *p; p++) s += (char)(*p >= 'A' && *p <= 'Z' ? *p - 'A' + 'a' : *p);
    static const char* const no[] = {"pass", "token", "secret", "consent", "accept", "notice", "agree", "upload", "feed", "share", "report", "spot", "send", "submit", "remote", "server", "host", "port",
                                     "neton", "nettcp", "udp", "lat", "lon", "locat", "grid", "altm", "myhome", "call", "tx.", "forward", "fwd", "kiss", "seen", "counter", "last", "version", "rotator", "rotor",
                                     "rec", "bitson", "unkon", "webhook", "mqtt", "decrypt", "license", "licence",
                                     "satarm", "autoarm", "autostart", "fired", "save", "export", "kml", "pngauto", "notify",             // what starts by itself or writes files
                                     "zoom", "view", "show", "listh", "panel", "tablescale"};                                         // how the screen looks: no reason to start the radio again
    for (const char* x : no) if (s.find(x) != std::string::npos) return false;
    return !s.empty() && s.size() < 64;
}

inline std::string text(const Key& k, double num, const std::string& str) {
    char b[48];
    switch (k.type) {
        case 'b': return num != 0 ? "b1" : "b0";
        case 'i': std::snprintf(b, sizeof b, "i%lld", (long long)std::llround(num)); return b;
        case 'd': std::snprintf(b, sizeof b, "d%.10g", num); return b;
        default: return "s" + str;
    }
}
inline bool parse(const std::string& t, char type, double& num, std::string& str) {
    if (t.empty() || t[0] != type) return false;
    if (type == 's') { if (t.size() > 600) return false; str = t.substr(1); return true; }
    char* e = nullptr;
    num = std::strtod(t.c_str() + 1, &e);
    if (e == t.c_str() + 1 || *e || !std::isfinite(num)) return false;
    if (type == 'b') num = num != 0;
    if (type == 'i' && std::fabs(num) > 4294967295.0) return false;
    return true;
}

class Registry {
public:
    // the settings of one Load flag; the same flag may serve several families (a screen shared by a group of modes)
    struct Entry { bool* flag = nullptr; std::map<std::string, Key> keys; std::vector<int> families; bool recorded = false; int loads = 0; };

    void note(const char* k, char type, double num, const std::string& str) {
        std::lock_guard<std::mutex> l(m_);
        if (cur_ < 0 || !allowed(k, type)) return;
        Key& e = v_[(size_t)cur_].keys[k];
        e.type = type; e.num = num; e.str = str;
    }
    // a screen of `family` (-1: something outside every screen) asks whether its settings are loaded; true: it loads them now. Settings that were loaded
    // outside a screen are loaded once more inside it, as nobody wrote down which they are
    bool visit(bool* flag, int family, int& idx, bool& first) {
        std::lock_guard<std::mutex> l(m_);
        idx = -1;
        for (size_t i = 0; i < v_.size() && idx < 0; i++) if (v_[i].flag == flag) idx = (int)i;
        if (idx < 0) { idx = (int)v_.size(); v_.push_back({}); v_.back().flag = flag; }
        Entry& e = v_[(size_t)idx];
        link(e, family);
        if (*flag && (family < 0 || e.recorded)) return false;
        *flag = true;
        e.recorded = family >= 0;
        first = e.loads++ == 0;
        return true;
    }
    int begin(int idx) { std::lock_guard<std::mutex> l(m_); const int was = cur_; cur_ = idx; v_[(size_t)idx].keys.clear(); stamp_++; return was; }
    void end(int was) { std::lock_guard<std::mutex> l(m_); cur_ = was; }
    unsigned stamp() const { std::lock_guard<std::mutex> l(m_); return stamp_; }   // moves when a screen has loaded: there may be settings it did not know before

    std::map<std::string, Key> keysOf(int family) const {
        std::lock_guard<std::mutex> l(m_);
        std::map<std::string, Key> o;
        for (const Entry& e : v_) if (of(e, family)) o.insert(e.keys.begin(), e.keys.end());
        return o;
    }
    bool known(int family) const { std::lock_guard<std::mutex> l(m_); for (const Entry& e : v_) if (e.recorded && of(e, family)) return true; return false; }
    // the screens that hold one of these settings load them again
    void reload(int family, const std::vector<std::string>& changed) {
        std::lock_guard<std::mutex> l(m_);
        for (Entry& e : v_) {
            if (!of(e, family)) continue;
            for (const std::string& k : changed) if (e.keys.count(k)) { *e.flag = false; break; }
        }
    }
private:
    static bool of(const Entry& e, int family) { for (int f : e.families) if (f == family) return true; return false; }
    static void link(Entry& e, int family) { if (family >= 0 && !of(e, family)) e.families.push_back(family); }
    std::vector<Entry> v_;
    int cur_ = -1;
    unsigned stamp_ = 0;
    mutable std::mutex m_;
};

inline Registry& registry() { static Registry r; return r; }
// the family whose screen is drawn now on this thread, -1 outside; and whether a Load is open on it (the settings store then writes the reads down)
inline int& family() { static thread_local int f = -1; return f; }
inline bool& loading() { static thread_local bool l = false; return l; }

struct Scope {   // around the calls into a mode's screen
    int was;
    explicit Scope(int f) : was(family()) { family() = f; }
    ~Scope() { family() = was; }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
};

class Load {   // true once: the caller loads its settings now. The flag must live as long as the program (a mode's static state)
public:
    explicit Load(bool& flag) {
        int idx = -1;
        now_ = registry().visit(&flag, family(), idx, first_);
        if (!now_ || family() < 0) return;
        open_ = true;
        was_ = registry().begin(idx); wasLoading_ = loading(); loading() = true;
    }
    ~Load() { if (open_) { registry().end(was_); loading() = wasLoading_; } }
    Load(const Load&) = delete;
    Load& operator=(const Load&) = delete;
    explicit operator bool() const { return now_; }
    bool first() const { return first_; }   // the first time since the program started: what is not a setting (the centre of a map) is set then only
private:
    bool now_ = false, first_ = false, open_ = false, wasLoading_ = false;
    int was_ = -1;
};

// ---- to and from a bookmark. P: the settings store (plat::Prefs, or a map in the test)
template <class P> std::map<std::string, std::string> capture(int fam, P& p) {
    std::map<std::string, std::string> o;
    for (const auto& kv : registry().keysOf(fam)) {
        const Key& k = kv.second;
        double v = k.num; std::string s;
        if (k.type == 'b') v = p.getB(kv.first.c_str(), k.num != 0) ? 1 : 0;
        else if (k.type == 'i') v = (double)p.getI(kv.first.c_str(), (long)k.num);
        else if (k.type == 'd') v = p.getD(kv.first.c_str(), k.num);
        else { s = p.getS(kv.first.c_str(), k.str); if (s.size() > 500) continue; }
        o[kv.first] = text(k, v, s);
    }
    return o;
}
// Writes the settings the mode knows; those are taken out of `want`, the rest waits for a screen that has not been opened yet. The names of the changed ones
template <class P> std::vector<std::string> apply(int fam, P& p, std::map<std::string, std::string>& want) {
    std::vector<std::string> changed;
    const std::map<std::string, Key> known = registry().keysOf(fam);
    const std::map<std::string, std::string> now = capture(fam, p);
    for (auto it = want.begin(); it != want.end();) {
        const auto k = known.find(it->first);
        if (k == known.end()) { ++it; continue; }
        double v = 0; std::string s;
        const auto cur = now.find(it->first);
        if (allowed(it->first.c_str(), k->second.type) && parse(it->second, k->second.type, v, s) && (cur == now.end() || cur->second != text(k->second, v, s))) {
            if (k->second.type == 'b') p.setB(it->first.c_str(), v != 0);
            else if (k->second.type == 'i') p.setI(it->first.c_str(), (long)std::llround(v));
            else if (k->second.type == 'd') p.setD(it->first.c_str(), v);
            else p.setS(it->first.c_str(), s);
            changed.push_back(it->first);
        }
        it = want.erase(it);
    }
    registry().reload(fam, changed);
    return changed;
}

}  // namespace modeset
