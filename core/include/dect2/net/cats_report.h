// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CATS balloons on the amateur SondeHub map (#1042): received positions go straight to SondeHub's amateur database with this station as the
// receiver. Through FELiNET they reach that map only by way of a gateway, which is then shown as the receiving station.
// Format and rules: the pages "API (Beta)" and "Amateur Balloon Telemetry Format" of the SondeHub wiki (github.com/projecthorus/sondehub-infra/wiki).
//  - HTTPS PUT of a JSON array to <server>/amateur/telemetry, and the station's own record to <server>/amateur/listeners before the first
//    report, every 6 hours while balloons are heard, and when the position changed. No account and no passcode.
//  - At most one upload in 15 s. 5xx and no answer: up to 5 tries, the wait doubles. Any other answer is final.
//  - Sent: packets from a radio (no recording, no test signal), checksum good, balloon icon, real callsign and position, heard on the air only
//    (no Internet hop in the route), and each packet once in 30 s, also when a digipeater repeats it.
// Off until the user ticks it; nothing is sent without a callsign and a station position. ONAIR_SONDEHUB=0 switches it off (tests).
#pragma once
#include "dect2/cats/cats.h"
#include "dect2/net/sondehub.h"
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace dect2 {
namespace catsreport {

constexpr int kBalloonIcon = 13;            // the CATS standard's icon table
constexpr double kDuplicateS = 30, kUploadEveryS = 15, kListenerEveryS = 6 * 3600;
constexpr int kTries = 5;

struct Config {
    bool enabled = false;
    std::string call;                       // uploader_callsign, from the station setting
    std::string server = SondeHubConfig().server;   // tests point it at a fake server on localhost
};
struct Status {
    bool connected = false;                 // the last upload was taken
    uint64_t sent = 0;                      // reports SondeHub took
    uint64_t skipped = 0, duplicates = 0;   // packets kept back by the rules / heard again within 30 s
    uint64_t dropped = 0;                   // reports refused or given up
    std::string skipWhy, lastError;
};

// One telemetry object, "" when the packet must not be sent (why: the reason). wallUtc: when it was received.
std::string reportJson(const Config& c, const SondeHubStation& st, const cats::Packet& p, double wallUtc, std::string* why = nullptr);
uint64_t packetHash(const std::vector<uint8_t>& whiskers);   // without the route, which every digipeater changes

// The queue and the uploads. t is a steady clock in seconds given by the caller, so that the tests need no waiting.
class Reporter {
public:
    void configure(const Config& c);
    void setStation(const SondeHubStation& st);
    void submit(const cats::Packet& p, double wallUtc, double t);   // never blocks
    void step(double t);                    // sends what is due; blocks for the request. One thread only.
    Status status() const;
    std::string lastJson() const;           // the body of the last telemetry upload
private:
    int put(const Config& c, const char* path, const std::string& body, std::string& text);
    void failed(double t, const std::string& why);
    mutable std::mutex mu_;
    Config cfg_;
    SondeHubStation st_;
    Status stat_;
    std::string lastJson_, lastListener_;
    std::deque<std::string> q_;
    std::vector<std::string> batch_;        // being sent: a retry sends exactly the same
    std::map<uint64_t, double> seen_;
    int tries_ = 0;
    double nextT_ = -1e18, listenerT_ = -1e18;
    uint64_t gen_ = 0;                      // grows when the settings change: an upload that still runs is then forgotten
};

// The program's one reporter with its thread
bool available();                           // false when this build has no HTTPS
void configure(const Config& c);            // cheap when nothing changed
void setStation(const SondeHubStation& st);
void submit(const cats::Packet& p);
Status status();

}  // namespace catsreport
}  // namespace dect2
