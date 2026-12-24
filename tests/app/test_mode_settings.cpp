// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The settings of a mode inside a bookmark (app/state/mode_settings.h): what a screen reads while it loads is its settings, a bookmark keeps the values,
// a recall writes them back and has the screen load again, and nothing outside the mode's own settings can be set by a bookmark.
#include "../../app/state/mode_settings.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct Store {   // the settings store as rx_prefs.cpp has it, on a map
    std::map<std::string, std::string> m;
    static void note(const char* k, char t, double n, const std::string& s = std::string()) { if (modeset::loading()) modeset::registry().note(k, t, n, s); }
    double num(const char* k, double d) { const auto i = m.find(k); return i == m.end() ? d : std::strtod(i->second.c_str(), nullptr); }
    double getD(const char* k, double d) { note(k, 'd', d); return num(k, d); }
    long getI(const char* k, long d) { note(k, 'i', (double)d); return (long)num(k, (double)d); }
    bool getB(const char* k, bool d) { note(k, 'b', d); return num(k, d) != 0; }
    std::string getS(const char* k, const std::string& d) { note(k, 's', 0, d); const auto i = m.find(k); return i == m.end() ? d : i->second; }
    void setD(const char* k, double v) { char b[40]; std::snprintf(b, sizeof b, "%.17g", v); m[k] = b; }
    void setI(const char* k, long v) { m[k] = std::to_string(v); }
    void setB(const char* k, bool v) { m[k] = v ? "1" : "0"; }
    void setS(const char* k, const std::string& v) { m[k] = v; }
} st;

struct Fax { bool loaded = false; int lpm = 0, loads = 0; bool slant = false; double ppm = 0; std::string chans; } fax;
static void faxLoad() {
    modeset::Load once(fax.loaded);
    if (!once) return;
    fax.lpm = (int)st.getI("marineLpm", 120); fax.slant = st.getB("marineAutoSlant", true); fax.ppm = st.getD("marineSlant", 0.0);
    fax.chans = st.getS("hfdlChans", "");
    st.getS("myNotes", "private"); st.getS("mcPassword", "x"); st.getB("mapSend", false); st.getD("adsbLat", 1); st.getI("remotePort", 80);
    fax.loads++;
}
static bool other = false;
static void otherLoad() { modeset::Load once(other); if (!once) return; st.getI("otherThing", 5); }
static void screen(int family, void (*load)()) { modeset::Scope s(family); load(); }

int main() {
    using Map = std::map<std::string, std::string>;
    CHECK(!modeset::registry().known(15), "nothing is known before the mode was open");
    st.getI("windowWidth", 800);
    screen(15, faxLoad); screen(15, faxLoad); screen(16, otherLoad);
    CHECK(fax.loads == 1 && fax.lpm == 120, "loaded once");
    st.getI("readLater", 1);
    const Map a = modeset::capture(15, st);
    CHECK(a.size() == 4 && a.at("marineLpm") == "i120" && a.at("marineAutoSlant") == "b1" && a.at("marineSlant") == "d0" && a.at("hfdlChans") == "s", "the mode's settings, %zu of them", a.size());
    CHECK(modeset::capture(16, st).size() == 1, "another mode has its own");

    // the user changes them, then opens the bookmark
    st.setI("marineLpm", 60); fax.lpm = 60; st.setD("marineSlant", -12.5); fax.ppm = -12.5; st.setS("hfdlChans", "21931");
    const Map b = modeset::capture(15, st);
    CHECK(b.at("marineLpm") == "i60" && b.at("marineSlant") == "d-12.5" && b.at("hfdlChans") == "s21931", "a second bookmark");
    Map want = a;
    std::vector<std::string> ch = modeset::apply(15, st, want);
    CHECK(ch.size() == 3 && want.empty() && !fax.loaded && other, "three came back, only this screen loads again: %zu", ch.size());
    screen(15, faxLoad);
    CHECK(fax.lpm == 120 && fax.ppm == 0 && fax.chans.empty() && fax.loads == 2, "the screen has them");
    want = a;
    CHECK(modeset::apply(15, st, want).empty() && fax.loaded, "the same again changes nothing");
    want = b; modeset::apply(15, st, want); screen(15, faxLoad);
    CHECK(fax.lpm == 60 && fax.ppm == -12.5 && fax.chans == "21931", "and the second one");

    // a bookmark from somebody else: only the mode's own settings, of the right type
    const Map before = st.m;
    want = {{"mapSend", "b1"}, {"mcPassword", "sx"}, {"adsbLat", "d5"}, {"windowWidth", "i5"}, {"otherThing", "i9"}, {"marineLpm", "b1"}, {"marineSlant", "dnan"}, {"marineAutoSlant", "b1x"}};
    ch = modeset::apply(15, st, want);
    CHECK(ch.empty() && st.m == before, "nothing foreign is written: %zu", ch.size());
    CHECK(want.size() == 5 && !want.count("marineLpm"), "what no open screen knows is left over: %zu", want.size());
    CHECK(!modeset::allowed("discordToken", 'i') && !modeset::allowed("tetraConsent", 'b') && !modeset::allowed("feedOn", 'b') && !modeset::allowed("someText", 's') && !modeset::allowed("stationLon", 'd'), "refused names");
    CHECK(modeset::allowed("mvSquelch", 'i') && modeset::allowed("ftxSub3", 'i') && modeset::allowed("hfdigDemod.ft8", 'i') && modeset::allowed("sameCountry", 'i') && modeset::allowed("pocsagBaud", 'i') && modeset::allowed("tetraSlotMode", 'i'), "ordinary ones");

    // a screen two modes share
    screen(17, faxLoad);
    CHECK(modeset::capture(17, st).size() == 4, "the second mode has the settings of the shared screen");
    // loaded outside every screen first (a getter another mode calls): loaded once more in its own screen, so that its settings are known
    static bool early = false;
    { modeset::Load once(early); CHECK((bool)once && early && once.first(), "a Load works outside a screen"); st.getI("earlyThing", 3); }
    { modeset::Load once(early); CHECK(!once, "once"); }
    CHECK(!modeset::registry().known(18), "nobody knows its settings");
    { modeset::Scope s(18); modeset::Load once(early); CHECK((bool)once && !once.first(), "again in its screen, not as the first time"); st.getI("earlyThing", 3); }
    { modeset::Scope s(18); modeset::Load once(early); CHECK(!once, "and that once"); }
    { modeset::Load once(early); CHECK(!once, "nor outside again"); }
    CHECK(modeset::registry().known(18) && modeset::capture(18, st).size() == 1, "its setting is kept");
    // the stamp tells a waiting bookmark that a screen has loaded
    static bool later = false;
    const unsigned s0 = modeset::registry().stamp();
    { modeset::Scope s(18); modeset::Load once(early); }
    CHECK(modeset::registry().stamp() == s0, "nothing loaded, nothing new");
    { modeset::Scope s(18); modeset::Load once(later); st.getI("tabThing", 1); }
    want = {{"tabThing", "i4"}};
    CHECK(modeset::registry().stamp() != s0 && modeset::apply(18, st, want).size() == 1 && !later && early, "a tab opened later takes its setting");

    // a setting of 32 bits (the FT8 bands of a multi-band run), and what a bookmark never carries
    static bool wide = false;
    { modeset::Scope s(19); modeset::Load once(wide); st.getI("mbMaskLo", 0); }
    st.setI("mbMaskLo", (long)0xC0000001u);
    want = modeset::capture(19, st);
    const long bands = st.getI("mbMaskLo", 0);
    st.setI("mbMaskLo", 0);
    CHECK(modeset::apply(19, st, want).size() == 1 && st.getI("mbMaskLo", 0) == bands, "32 bits come back");
    for (const char* k : {"aisSatArm", "sondeAutoStart", "sondeAutoFired", "sondeLiveKmlOn", "goesSaveCadu", "uatSaveRaw", "hfdigSstvAutoSave", "sarsatExport", "aisZoom", "acarsListH", "sarsatView", "vdl2ShowGs", "chv.cb.rec"})
        CHECK(!modeset::allowed(k, 'i') && !modeset::allowed(k, 'b'), "%s", k);
    CHECK(modeset::allowed("chv.cb.scanList", 's') && modeset::allowed("chv.cb.listen", 's') && !modeset::allowed("chv.cb.recDir", 's') && !modeset::allowed("x.listen", 's') && modeset::allowed("lrAutoSf", 'b') && modeset::allowed("dvbsAutoSvc", 'b'), "channel lists");

    if (failures) std::printf("mode settings: %d FAILED\n", failures); else std::printf("mode settings: all passed\n");
    return failures ? 1 : 0;
}
