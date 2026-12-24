// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Teletext, wide screen signalling and captions in the blanking lines: the generator's lines through the slicers directly and through the whole receiver. Simulated (atv_gen).
#include "dect2/atv/atv_vbi.h"
#include "dect2/atv/atv_testkit.h"
#include "../common/jobs.h"
#include <atomic>
#include <cmath>
#include <cstdio>
using namespace dect2;
using namespace dect2::atvkit;
using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

static float at(const AtvVbiSignal& s, double u) { const int i = (int)std::floor((u - s.startUs) / s.bitUs); return i >= 0 && i < (int)s.bits.size() && s.bits[(size_t)i] ? (float)s.amp : 0.f; }
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }

// the station's data lines through their slicers alone: every value comes back, a wrong check sum is refused
static void dataLines() {
    for (int cni : {0x000, 0x123, 0xABC, 0xEEE, 0xFFF}) {
        AtvVbi v; AtvClock c; c.month = 12; c.day = 24; c.hour = 20; c.minute = 15;
        const auto s = atvVpsSignal(cni, c);
        v.line625([&](double u) { return at(s, u); }, 16);
        char want[80]; snprintf(want, sizeof want, "station %03X, programme of 24.12. 20:15", cni);
        CHECK(v.status().vps == want, "VPS '%s' (want '%s')", v.status().vps.c_str(), want);
    }
    for (int l525 = 0; l525 < 2; l525++) for (int k = 0; k < 4; k++) {
        const int h[4] = {0, 9, 19, 23}, m[4] = {0, 45, 38, 59}, sec[4] = {0, 7, 20, 59}, f[4] = {0, 11, 24, 24};
        for (bool second : {false, true}) {
            AtvVbi v; const auto s = atvVitcSignal(l525, h[k], m[k], sec[k], f[k], second);
            const auto lv = [&](double u) { return at(s, u); };
            if (l525) v.line525(lv, second ? 277 : 14); else v.line625(lv, second ? 332 : 19);
            char want[32]; snprintf(want, sizeof want, "%02d:%02d:%02d:%02d", h[k], m[k], sec[k], f[k]);
            CHECK(v.status().timecode == want, "time code %d lines: '%s' (want '%s')", l525 ? 525 : 625, v.status().timecode.c_str(), want);
            AtvVbi w; auto bad = s; bad.bits[34] ^= 1;
            const auto lb = [&](double u) { return at(bad, u); };
            if (l525) w.line525(lb, 14); else w.line625(lb, 19);
            CHECK(w.status().timecode.empty(), "a time code with a wrong check sum is shown: '%s'", w.status().timecode.c_str());
        }
    }
    static const char* const copy[4] = {"4:3, copying free", "4:3, no more copies", "4:3, one copy allowed", "4:3, copying not allowed"};
    for (int k = 0; k < 4; k++) {
        AtvVbi v; const auto s = atvCgmsSignal(false, false, k);
        v.line525([&](double u) { return at(s, u); }, 20);
        CHECK(v.status().flags == copy[k], "CGMS-A '%s' (want '%s')", v.status().flags.c_str(), copy[k]);
    }
    { AtvVbi v; const auto s = atvCgmsSignal(true, false, 0); v.line525([&](double u) { return at(s, u); }, 20); CHECK(v.status().flags == "16:9, copying free", "CGMS-A '%s'", v.status().flags.c_str()); }
    {   // blank lines and a test bar are none of these
        AtvVbi v;
        for (int i = 0; i < 400; i++) { v.line625([](double) { return 0.f; }, 1 + i); v.line625([](double u) { return u > 12 && u < 22 ? 1.f : 0.f; }, 16); v.line525([](double u) { return u > 12 && u < 22 ? 1.f : 0.f; }, 20); }
        const auto& t = v.status();
        CHECK(t.vps.empty() && t.timecode.empty() && t.flags.empty() && t.xds.empty() && t.station.empty(), "data in an empty line: '%s' '%s' '%s'", t.vps.c_str(), t.timecode.c_str(), t.flags.c_str());
    }
}

int main() {
    dataLines();
    {   // bit layouts through the slicer on a simple level function
        AtvVbi v; const auto b = atvWssElements(0b1110);
        v.line625([&](double u) { const int i = (int)std::floor((u - 11.0) / 0.2); return i >= 0 && i < (int)b.size() ? (b[(size_t)i] ? 0.7f : 0.f) : 0.f; });
        CHECK(v.status().wssValid && v.status().wssAspect == 0b1110, "WSS bits %d", v.status().wssAspect);
        AtvVbi x; const auto bad = atvWssElements(0b1111);       // even parity
        x.line625([&](double u) { const int i = (int)std::floor((u - 11.0) / 0.2); return i >= 0 && i < (int)bad.size() ? (bad[(size_t)i] ? 0.7f : 0.f) : 0.f; });
        CHECK(!x.status().wssValid, "parity");
    }
    testjobs::Jobs jobs;   // the cases are independent: up to four at once, the output keeps their order
    for (double cnr : {44.0, 30.0}) jobs.add([=] {
        AtvGenConfig c; c.cnrDb = cnr; c.vbiTeletext = true; c.vbiWss = 0b1110;
        const Run r = run(c, 3.0);
        CHECK(r.tel.ttx != nullptr, "decoder");
        jprintf("CNR %.0f: teletext packets %llu, pages %zu, WSS '%s'\n", cnr, (unsigned long long)r.tel.ttxPackets, r.tel.ttx ? r.tel.ttx->pages().size() : 0, r.tel.wssText.c_str());
        CHECK(r.tel.ttxPackets > 300, "packets");
        CHECK(r.tel.wssText == "full format 16:9 (anamorphic)", "wss");
        TtxPage p; CHECK(r.tel.ttx && r.tel.ttx->page(100, p), "page 100");
        TtxGrid g; ttxRender(p, g);
        jprintf("  header: %s\n  row 1: %s\n", ttxRowText(g, 0).c_str(), ttxRowText(g, 1).c_str());
        CHECK(ttxRowText(g, 1).find("ONAIR TELETEXT TEST ROW 1") != std::string::npos, "row text");
    });
    {   AtvGenConfig c; c.cnrDb = 40; const Run r = run(c, 2.0); CHECK(r.tel.ttxPackets == 0 && r.tel.wssText.empty(), "no data: %llu", (unsigned long long)r.tel.ttxPackets); }
    {   AtvGenConfig c; c.sys = kAtvM; c.cnrDb = 40; c.vbiCaptions = "HELLO FROM LINE 21 "; const Run r = run(c, 3.0); jprintf("captions: '%s'\n", r.tel.captions.c_str()); CHECK(r.tel.captions.find("HELLO") != std::string::npos, "captions"); }
    jobs.add([=] {   // a station with everything: its own teletext text, name and clock, VPS, time code, copy flag, test lines, at a usual reception and a weak one
        for (double cnr : {42.0, 30.0}) {
            AtvGenConfig c; c.cnrDb = cnr; c.vbiTeletext = true; c.vbiText = "Welcome to the news page. The weather stays dry with some wind from the west.";
            c.vbiStation = "KRIS TV"; c.vbiCni = 0x5A7; c.vbiVitc = true; c.vbiCopy = 2; c.vbiTestLine = 17; c.clockUtc = 1797919200 + 0.0; c.clockOffset = 4 * 3600;   // 2026-12-22 06:00:00 UTC
            const Run r = run(c, 4.0);
            jprintf("CNR %.0f: station '%s', VPS '%s', time code '%s', flags '%s', %llu packets\n", cnr, r.tel.station.c_str(), r.tel.vps.c_str(), r.tel.timecode.c_str(), r.tel.flags.c_str(), (unsigned long long)r.tel.ttxPackets);
            CHECK(has(r.tel.station, "KRIS TV"), "station '%s'", r.tel.station.c_str());
            CHECK(has(r.tel.vps, "station 5A7, programme of 22.12. 10:00"), "VPS '%s'", r.tel.vps.c_str());
            CHECK(r.tel.timecode.rfind("10:00:0", 0) == 0, "time code '%s'", r.tel.timecode.c_str());
            CHECK(!r.tel.flags.empty(), "copy flag");
            TtxPage p; TtxGrid g; std::string text;
            if (r.tel.ttx && r.tel.ttx->page(100, p)) { ttxRender(p, g); for (int row = 0; row < 25; row++) text += ttxRowText(g, row) + "\n"; }
            CHECK(has(text, "Welcome to the news") && has(text, "west"), "the teletext text: %s", text.c_str());
        }
    });
    jobs.add([=] {   // the station's name without teletext pages: packet 8/30 alone
        AtvGenConfig c; c.cnrDb = 40; c.vbiStation = "SMALL TV"; c.clockUtc = 1797919200;
        const Run r = run(c, 3.5);
        CHECK(has(r.tel.station, "SMALL TV") && r.tel.ttx->pages().empty(), "name alone: '%s', %zu pages", r.tel.station.c_str(), r.tel.ttx->pages().size());
    });
    jobs.add([=] {   // 525 lines: captions, name, time code and copy flag together
        AtvGenConfig c; c.sys = kAtvM; c.colour = kAtvNtsc; c.cnrDb = 40; c.vbiCaptions = "GOOD EVENING FROM THE STUDIO"; c.vbiStation = "KRIS"; c.vbiVitc = true; c.vbiCopy = 3; c.clockUtc = 1797919200;
        const Run r = run(c, 5.0);
        jprintf("525: captions '%s', XDS '%s', time code '%s', flags '%s'\n", r.tel.captions.c_str(), r.tel.xds.c_str(), r.tel.timecode.c_str(), r.tel.flags.c_str());
        CHECK(has(r.tel.captions, "GOOD EVENING FROM THE STUDIO"), "captions '%s'", r.tel.captions.c_str());
        CHECK(has(r.tel.xds, "KRIS"), "XDS '%s'", r.tel.xds.c_str());
        CHECK(r.tel.timecode.rfind("06:00:0", 0) == 0, "time code '%s'", r.tel.timecode.c_str());
        CHECK(r.tel.flags == "4:3, copying not allowed", "flags '%s'", r.tel.flags.c_str());
    });
    jobs.run();
    jprintf(fails ? "atv_vbi: %d FAILED\n" : "atv_vbi: all passed\n", fails.load());
    return fails ? 1 : 0;
}
