// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The two optional prediction sources of sonde_extpred.h with their own background threads (the app decides when they may run: only when the
// user switched them on and the network is allowed):
//  - TawhiriClient: asks the Tawhiri server the user runs, at most every 120 s per sonde, and keeps the winds of its answer;
//  - PredictionFeedRunner: one connection (WSS, MQTT) to the radiosonde network's prediction feed, driving a PredictionFeed.
// The UI thread only calls the small functions below, which copy under a mutex.
#pragma once
#include "dect2/sonde/sonde_extpred.h"
#include <atomic>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2 {
class TlsStream;
namespace sondepred {

// LIFETIME (both classes below): the object must outlive its thread. stop() joins for about 2 s and then DETACHES a thread that is still
// running, and that thread still uses the object's members. So create one on the heap (or as a program-long static), call stop() when the
// program closes, and never destroy it afterwards: the app leaks them on purpose.
class TawhiriClient {
public:
    ~TawhiriClient();
    double minGapS = 120;
    // Starts a request when none is running and `serial` was not asked of this `base` within minGapS (nowS: any steady clock, seconds): a new
    // server is asked at once, and the answers of an old one are never used for the new one. false when nothing started.
    bool request(const std::string& serial, const std::string& base, double lat, double lon, double altM, double unixT, double ascentMs, double burstM,
                 double descentMs, double nowS);
    // The newest winds of `base` for `serial` (source "your Tawhiri server") and the number of answers so far (changes with every new answer).
    bool get(const std::string& serial, const std::string& base, ForecastWinds& w, unsigned& stamp) const;
    std::string status() const;
    // The program is closing: a request in flight is cancelled and the thread is joined (at most about 2 s, then left to end alone).
    void stop();
private:
    mutable std::mutex mu_;
    std::map<std::string, ForecastWinds> done_;
    std::map<std::string, double> asked_;
    std::string status_;
    unsigned count_ = 0;
    std::atomic<bool> busy_{false}, cancel_{false};
    std::thread th_;
};

class PredictionFeedRunner {
public:
    PredictionFeedRunner();
    ~PredictionFeedRunner();
    // On: the thread connects (after the backoff) and listens; off: the connection is closed and the thread idles.
    // The connection is made only while a sonde is being received (heard() within 15 s) and dropped after kNoSondeS without one.
    void enable(bool on);
    // The sonde `serial` is being received now.
    void heard(const std::string& serial);
    // The predictions received within the last maxAgeS, the newest per serial and only for sondes still subscribed (a copy).
    std::vector<PredictionFeed::Prediction> snapshot(double maxAgeS = 1800) const;
    std::string status() const;
    // The program is closing: the socket is shut down, the thread told to end and joined (at most about 2 s, then left to end alone).
    void stop();
    static constexpr double kNoSondeS = 600;    // no sonde heard for this long: the connection is dropped
    static constexpr double kSilenceS = 90;     // nothing read for this long: the connection is dropped
    static constexpr double kHandshakeS = 15;   // the upgrade and CONNACK must be done within this
private:
    void run();
    mutable std::mutex mu_;
    std::atomic<bool> on_{false}, quit_{false};
    std::map<std::string, double> heardAt_;
    std::map<std::string, PredictionFeed::Prediction> latest_;
    std::string status_;
    std::mutex liveMu_;
    TlsStream* live_ = nullptr;   // the open stream, so that stop() can shut it down from another thread
    std::atomic<bool> cancel_{false}, finished_{false};
    std::thread th_;
};

}  // namespace sondepred
}  // namespace dect2
