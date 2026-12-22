// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The analysers of the receiver's own decodes (docs/SMART5-ham-3.9.md, SMART5-voice-3.9.md, SMART5-pager-3.9.md, SMART5-hfutil-3.9.md): what the smart analysers of
// core/include/dect2/insight found in this receiver's own decodes. On by default; they are fed through the automation analyser hook and the FT8 view,
// and every finding also goes on as an automation event "insight.<kind>". Offline; per talkgroup or system, never per radio.
#include "dect2/common/incognito.h"
#include "../d40/d40_ui.h"
#include "../app.h"
#include "dect2/insight/live.h"
#include "dect2/hfdl/hfdl_proto.h"
#include <cmath>
#include <cctype>
#include <fstream>
#include <sstream>
#include "../smart5/smart5_ui.h"
#include <algorithm>
#include <cstdio>
#include <ctime>
#include <map>
#include <set>

namespace in = dect2::insight;

namespace {

struct State {
    bool started = false, on = true;
    double nextTick = 0, nextSave = 0, lastFtx = 0;
    std::set<std::pair<double, std::string>> ftxSeen;   // FT8 decodes already handed to the hub (slot, message)
    // the field feeds (docs/SMART5-field-3.9.md): what of each receiver's telemetry was handed over already
    double nextFeed = 0, lastFeedWall = 0;
    std::map<uint32_t, uint32_t> flarmPackets;
    uint64_t hfdlSerial = 0;
    double meshSec = -1, lwSec = -1;
    std::map<std::string, int64_t> meterSeen;
} S;

std::string fieldPath(const char* name) { return plat::dataDir() + "/insight_" + name + ".txt"; }
std::string readFile(const std::string& p) { std::ifstream in(p); std::stringstream ss; ss << in.rdbuf(); return ss.str(); }
void writeFile(const std::string& p, const std::string& text) { dect2::SaveStream out(p, std::ios::trunc); out << text; }

std::set<std::string> mineSet() {
    std::set<std::string> m; std::istringstream in(plat::prefs().getS("wmbusMine", ""));
    for (std::string l; std::getline(in, l);) if (!l.empty()) m.insert(l);
    return m;
}

void fieldLoad() {
    in::live().with([](in::Hub& h) {
        h.field().hfdl().load(readFile(fieldPath("hfdl")));
        h.field().navtexInForce().load(readFile(fieldPath("navtex")));
        for (const auto& k : mineSet()) {
            std::string f = k; for (auto& c : f) if (!std::isalnum((unsigned char)c)) c = '_';
            h.field().leakFor(k).load(readFile(fieldPath(("meter_" + f).c_str())));
        }
    });
}
void fieldSave() {
    std::string hf, nt; std::vector<std::pair<std::string, std::string>> meters;
    in::live().with([&](in::Hub& h) {
        hf = h.field().hfdl().save(); nt = h.field().navtexInForce().save();
        for (const auto& [k, m] : h.field().leaks()) { std::string f = k; for (auto& c : f) if (!std::isalnum((unsigned char)c)) c = '_'; meters.push_back({"meter_" + f, m.save()}); }
    });
    writeFile(fieldPath("hfdl"), hf); writeFile(fieldPath("navtex"), nt);
    for (const auto& [n, t] : meters) writeFile(fieldPath(n.c_str()), t);
}

// once a second: the new parts of the running receiver's telemetry go to the field analysers (FLARM, HFDL, mesh, LoRaWAN, my meters)
void fieldFeed(App& a, double now) {
    if (now < S.nextFeed) return;
    S.nextFeed = now + 1;
    const double dt = S.lastFeedWall > 0 ? std::min(5.0, now - S.lastFeedWall) : 1;
    S.lastFeedWall = now;
    if (receiverLocationSet()) in::live().with([](in::Hub& h) { h.field().setHome(plat::prefs().getD("adsbLat", 0), plat::prefs().getD("adsbLon", 0)); });
    const int st = a.rx.standard;
    in::live().with([&](in::Hub& h) {
        auto& f = h.field();
        if (st == 67) {   // FLARM / OGN: thermals
            for (const auto& ac : a.rx.flarm.aircraft) {
                if (!ac.hasPos) continue;
                uint32_t& last = S.flarmPackets[ac.id];
                if (ac.packets == last) continue;
                last = ac.packets;
                dect2::TrafficFix x; x.id = ac.id; x.t = now - ac.ageSec; x.lat = ac.lat; x.lon = ac.lon; x.altM = ac.altM;
                x.speedMs = ac.speedKmh / 3.6; x.climbMs = ac.climbMs; x.reportsGround = !ac.airborne;
                f.flarmFix(x, h.pending());
            }
        } else if (st == 36) {   // HFDL: what was listened to, and the ground stations heard
            std::vector<int> khz;
            for (const auto& c : a.rx.hfdl.channels) if (c.inBand) khz.push_back((int)std::lround(c.freqHz / 1e3));
            f.hfdlListened(now, khz, dt);
            const auto& m = a.rx.hfdl.messages;   // newest first
            if (!m.empty() && m.front().serial < S.hfdlSerial) S.hfdlSerial = 0;   // the receiver restarted
            for (auto it = m.rbegin(); it != m.rend(); ++it) {
                if (it->serial <= S.hfdlSerial) continue;
                S.hfdlSerial = it->serial;
                if (!it->uplink || it->gsId <= 0) continue;
                const auto* gs = dect2::hfdlStation(it->gsId);
                f.hfdlHeard(it->wallTime > 0 ? (double)it->wallTime : now, it->gsId, (int)std::lround(it->freqHz / 1e3), it->snrDb, it->squitter,
                            gs ? gs->name : "", gs ? gs->lat : 0, gs ? gs->lon : 0, gs != nullptr, h.pending());
            }
        } else if (st == 21) {   // mesh: census (Meshtastic, MeshCore, LoRa APRS, MeshCom) and the LoRaWAN frames heard there
            const auto& t = a.rx.mesh;
            if (t.timeSec < S.meshSec) S.meshSec = -1;
            std::map<std::string, std::string> roles;
            for (const auto& n : t.nodes) if (!n.role.empty()) roles[n.id] = n.role;
            for (const auto& p : t.packets) {   // oldest first
                if (p.timeSec <= S.meshSec) continue;
                S.meshSec = p.timeSec;
                const double tw = p.unixTime > 0 ? p.unixTime : now - (t.timeSec - p.timeSec);
                if (p.protocol == 5) {
                    dect2::LwHealthFrame x; x.t = tw; x.mtype = p.mtype; x.sf = p.sf; x.crcOk = p.crcOk;
                    if (p.mtype >= 2 && p.mtype <= 5) { x.devAddr = p.from; x.fcnt = (long)p.packetId; } else x.devEui = p.from;
                    f.lorawan(x, h.pending());
                    continue;
                }
                dect2::MeshCensusFrame x; x.t = tw; x.from = p.from; x.type = p.type; x.packetId = p.packetId; x.hopStart = p.hopStart; x.hopLimit = p.hopLimit;
                x.sf = p.sf; x.bwHz = p.bwHz; x.cr = p.cr; x.payloadBytes = p.size; x.preamble = p.protocol == 1 ? 16 : 8; x.crcOk = p.crcOk;
                auto r = roles.find(p.from); if (r != roles.end()) x.role = r->second;
                f.mesh(x, h.pending());
            }
        } else if (st == 201) {   // LoRaWAN mode
            const auto& lg = a.rx.lorawan.log;   // newest first
            if (!lg.empty() && lg.front().sec < S.lwSec) S.lwSec = -1;
            for (auto it = lg.rbegin(); it != lg.rend(); ++it) {
                if (it->sec <= S.lwSec) continue;
                S.lwSec = it->sec;
                if (!it->lorawan) continue;
                dect2::LwHealthFrame x; x.t = it->wallTime > 0 ? (double)it->wallTime : now; x.mtype = it->mtype; x.sf = it->fsk ? 0 : it->sf; x.crcOk = !it->hasCrc || it->crcOk;
                if (it->hasDevAddr) { char b[12]; snprintf(b, sizeof b, "%08X", (unsigned)it->devAddr); x.devAddr = b; x.fcnt = it->fcnt; }
                if (it->mtype == 0 && it->devEui) { char b[20]; snprintf(b, sizeof b, "%016llX", (unsigned long long)it->devEui); x.devEui = b; }
                f.lorawan(x, h.pending());
            }
        } else if (st == 87) {   // wireless M-Bus: only the meters marked as the user's own
            const auto mine = mineSet();
            if (mine.empty()) return;
            for (const auto& d : a.rx.wmbus.devices) {
                const std::string key = d.mfr + " " + d.id;
                if (!mine.count(key) || d.encrypted) continue;
                int64_t& seen = S.meterSeen[key];
                if (d.lastSeen <= seen) continue;
                seen = d.lastSeen;
                for (const auto& r : d.records) {
                    if (!r.numeric || r.func != 0 || r.storage != 0 || r.tariff != 0 || r.quantity.find("Volume") == std::string::npos) continue;
                    double litres;
                    if (dect2::WaterLeakCheck::litresFrom(r.number, r.value, litres)) { f.meter(key, d.lastSeen, litres, h.pending()); break; }
                }
            }
        }
    });
}

std::string heatPath() { return plat::dataDir() + "/insight_heatmap.txt"; }

int tzOffset() {
    const time_t now = time(nullptr);
    tm lt = *localtime(&now);
    tm gt = *gmtime(&now);
    gt.tm_isdst = lt.tm_isdst;
    return (int)difftime(mktime(&lt), mktime(&gt));
}

void station() {
    in::live().setStation(plat::prefs().getS("ham.call", ""), plat::prefs().getS("ham.grid", ""));
}

void start() {
    S.started = true;
    S.on = plat::prefs().getB("insight.on", true);
    in::live().setTzOffset(tzOffset());
    in::live().loadHeatmap(heatPath());
    fieldLoad();
    station();
    in::live().enable(S.on);
}

void tick(App& a) {
    if (!S.started) start();
    const double now = (double)time(nullptr);
    if (S.on) fieldFeed(a, now);
    if (!S.on || now < S.nextTick) return;
    S.nextTick = now + 30;
    station();
    in::live().tick(now, {a.freqMhz * 1e6});   // the findings go on as automation events
    if (now >= S.nextSave) { if (S.nextSave > 0) { in::live().saveHeatmap(heatPath()); fieldSave(); } S.nextSave = now + 600; }
}

}  // namespace

// the FT8 / FT4 / JS8 view hands its decodes over (hfdig_ftx_ui.cpp); only the ones newer than the last seen
void insightFeedFtx(double slotUtc, double dialHz, const std::string& msg, float snr) {
    if (!S.on || slotUtc < S.lastFtx - 300) return;   // the list is handed over every frame: older ones were seen before
    if (!S.ftxSeen.insert({slotUtc, msg}).second) return;
    if (slotUtc > S.lastFtx) {
        S.lastFtx = slotUtc;
        while (!S.ftxSeen.empty() && S.ftxSeen.begin()->first < S.lastFtx - 600) S.ftxSeen.erase(S.ftxSeen.begin());
    }
    in::live().onFtx(slotUtc, in::hamBand(dialHz), msg, snr);
}

// the pager view's "Hide automatic pages": the capcode sends automatic or test pages (the hub's key is "<protocol> <address>"); cached a few seconds
bool insightAnalysisOn() { return S.on; }

bool insightPagerAutomatic(const char* protocol, uint32_t address) {
    static std::map<std::string, bool> cache;
    static double at = 0;
    if (!S.on) return false;
    const double now = ImGui::GetTime();
    if (now - at > 3) { cache.clear(); at = now; }
    const std::string key = std::string(protocol) + " " + std::to_string(address);
    auto it = cache.find(key);
    if (it == cache.end()) {
        bool v = false;
        in::live().with([&](in::Hub& h) { v = h.pagerPatterns().automatic(key); });
        it = cache.emplace(key, v).first;
    }
    return it->second;
}

// the FT8 / FT4 / JS8 view: "" or the call this one is probably a busted copy of (one character from a call heard often); cached a few seconds
std::string insightBustedHint(const std::string& call, std::string* why) {
    static std::map<std::string, std::pair<std::string, std::string>> cache;
    static double at = 0;
    if (!S.on || call.empty() || call[0] == '<') return {};
    const double now = ImGui::GetTime();
    if (now - at > 3) { cache.clear(); at = now; }
    auto it = cache.find(call);
    if (it == cache.end()) {
        in::BustVerdict v;
        in::live().with([&](in::Hub& h) { v = h.bustedCalls().check(call); });
        it = cache.emplace(call, std::make_pair(v.likely, v.why)).first;   // only a likely call counts: FT8 messages hold non-call words too
    }
    if (why) *why = it->second.second;
    return it->second.first;
}

void insightTick(App& a) {
    tick(a);
    d40Tick(a);   // 4.0 features wired into the mode screens (app/d40, docs/WIRING-4.0.md)
    smart5Tick(a);   // the analysers of broadcast, TV, satellites, GNSS and science (app/smart5), whatever screen is open
}

bool wmbusIsMine(const std::string& meterKey) { return mineSet().count(meterKey) > 0; }
void wmbusSetMine(const std::string& meterKey, bool mine) {
    auto m = mineSet();
    if (mine) m.insert(meterKey); else m.erase(meterKey);
    std::string t; for (const auto& k : m) t += k + "\n";
    plat::prefs().setS("wmbusMine", t);
    plat::prefs().flush();
}
