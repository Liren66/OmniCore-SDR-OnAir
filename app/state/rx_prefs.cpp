// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The settings store as one receiver sees it (docs/multi-sdr.md): the keys that belong to a receiver (radio, mode, frequency, gain)
// get the prefix "rx<N>_" for receiver N >= 2; receiver 1 and every shared key keep today's names, so nothing is lost.
#include "../platform/platform.h"
#include "mode_settings.h"
#include "radio_place.h"
#include "streamer_keys.h"
#include <cstring>
#include <map>
#include <mutex>

namespace plat {
int gPrefRx = 1;

static std::mutex gPlaceMu;   // settings are read from other threads too
static std::map<int, std::string>& places() { static std::map<int, std::string> m; return m; }
std::string radioPlace() { std::lock_guard<std::mutex> lk(gPlaceMu); return places()[gPrefRx]; }
void setRadioPlace(const std::string& place) { std::lock_guard<std::mutex> lk(gPlaceMu); places()[gPrefRx] = place; }

namespace {
bool perReceiver(const char* k) {
    static const char* const kPre[] = {"freqMhz", "lna", "vga", "gain", "amp", "family", "subMode", "gLna", "gVga", "gAmp", "fFreq", "agcOn", "devName", "bw", "standard", "dtmbBw", "isdbtBw"};
    for (const char* p : kPre) if (!strncmp(k, p, strlen(p))) return true;
    return false;
}

struct RxPrefs : Prefs {
    Prefs& b() { return basePrefs(); }
    // Streamer mode: a hidden key reads as not saved (the caller's default), and writing it does nothing, so the stored value survives untouched
    bool hidden(const char* k) {
        const streamer::KeyClass c = streamer::keyClass(k);
        if (c == streamer::KeyClass::None || !b().getB("streamerMode", false)) return false;
        return c == streamer::KeyClass::Location ? b().getB("streamerHideLocation", true) : b().getB("streamerHideCallsign", false);
    }
    std::string key(const char* k) const {
        if (*radioplace::part(k)) return radioplace::storeKey(radioPlace(), k);   // the location of a remote radio (#1056)
        return gPrefRx > 1 && perReceiver(k) ? "rx" + std::to_string(gPrefRx) + "_" + k : std::string(k);
    }
    bool has(const char* k) override { return !hidden(k) && b().has(key(k).c_str()); }
    // a mode screen that loads its settings: what it reads is written down for the bookmarks (mode_settings.h)
    static void note(const char* k, char type, double num, const std::string& str = std::string()) { if (modeset::loading()) modeset::registry().note(k, type, num, str); }
    double getD(const char* k, double d) override { note(k, 'd', d); return hidden(k) ? d : b().getD(key(k).c_str(), d); }
    long getI(const char* k, long d) override { note(k, 'i', (double)d); return hidden(k) ? d : b().getI(key(k).c_str(), d); }
    bool getB(const char* k, bool d) override { note(k, 'b', d ? 1 : 0); return hidden(k) ? d : b().getB(key(k).c_str(), d); }
    std::string getS(const char* k, const std::string& d) override { note(k, 's', 0, d); return hidden(k) ? d : b().getS(key(k).c_str(), d); }
    void setD(const char* k, double v) override { if (hidden(k)) return; b().setD(key(k).c_str(), v); }
    void setI(const char* k, long v) override { if (hidden(k)) return; b().setI(key(k).c_str(), v); }
    void setB(const char* k, bool v) override { if (hidden(k)) return; b().setB(key(k).c_str(), v); }
    void setS(const char* k, const std::string& v) override { if (hidden(k)) return; b().setS(key(k).c_str(), v); }
    std::vector<Channel> getChannels() override { return b().getChannels(); }
    void setChannels(const std::vector<Channel>& c) override { b().setChannels(c); }
    void flush() override { b().flush(); }
    std::string setAside() override { return b().setAside(); }
    std::vector<dect2::backup::PrefItem> dumpAll() override { return b().dumpAll(); }
};
}

Prefs& prefs() { static RxPrefs p; return p; }
}
