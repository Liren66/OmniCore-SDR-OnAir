// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Two optional prediction sources for the landing predictor (5.5), both off by default and only used when the app may use the network:
//  - a Tawhiri server the user typed in (API v1, https://github.com/cuspaceflight/tawhiri, docs/api.rst): the request URL and the parser of its
//    answer, a path of time-stamped points that windsFromPath() (sonde_predict.h) turns into one more wind model;
//  - the radiosonde network's live prediction feed: one MQTT-over-WebSocket connection, subscribed to `prediction/<serial>` of the sondes being
//    received now. PredictionFeed is a pure state machine over bytes (no socket, no clock, no TLS): the app opens the WSS connection, hands it
//    the bytes it reads and writes the bytes it returns.
// Nothing here touches the network.
#pragma once
#include "dect2/sonde/sonde_predict.h"
#include <cstdint>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace dect2 {
namespace sondepred {

// ---- Tawhiri API v1 ---------------------------------------------------------------------------------------------------------------
// GET <serverBase>/api/v1/?profile=standard_profile&launch_latitude=..&launch_longitude=.. (0..360) &launch_datetime=RFC3339 (UTC)
// &launch_altitude=..&ascent_rate=..&burst_altitude=..&descent_rate=.. . A trailing '/' of serverBase is dropped. A sonde already
// descending asks with burstM = altM + 1 (the caller's job). The caller rounds the position it sends; the user's own position is never used.
// false for an empty base, a scheme other than http:// or https://, and the public prediction service's hosts: the public service must
// not be used (owner rule); only a server the user runs. tawhiriUrl returns "" for such a base, and for a non-finite
// latitude, longitude, altitude or time.
bool tawhiriBaseAllowed(const std::string& base);
std::string tawhiriUrl(const std::string& serverBase, double lat, double lon, double altM, double unixT, double ascentMs, double burstM, double descentMs);
// The "ascent" and "descent" stages as one path in time order (the point the stages share is kept once, longitudes -180..180). false and err
// on a non-JSON answer, an "error" fragment (err carries its description), or fewer than two points.
bool parseTawhiri(const std::string& json, std::vector<PathPoint>& path, std::string& err);

// ---- the network prediction feed ----------------------------------------------------------------------------------------------------
// One message of `prediction/<serial>`: {"serial", "type", "subtype", "datetime" (launch), "position" [lon, lat], "altitude", "ascent_rate",
// "descent_rate", "burst_altitude", "descending", "landed", "data": [{"time" (unix s), "lat", "lon", "alt"}], "last_position"}. The path is the
// "data" array, in time order; points with a missing or non-finite field are skipped. false and err when it is not JSON, has no serial or
// fewer than two usable points.
bool parseFeedPrediction(const std::string& json, std::string& serial, std::vector<PathPoint>& path, std::string& err);

// RFC 3339 text <-> Unix seconds (UTC, fractions of a second kept); the parser accepts "Z" and numeric offsets.
bool parseRfc3339(const std::string& s, double& unixT);
std::string formatRfc3339(double unixT);

// The WSS address the discovery endpoint (https://api.v2.sondehub.org/sondes/websocket) answers with as its body: wss://host[:port]/path
struct WssTarget { std::string host, path = "/"; int port = 443; };
bool parseWssUrl(const std::string& body, WssTarget& t);

// The MQTT connection of the feed, as bytes in and bytes out. Usage (the app, one thread): when the WSS TCP+TLS connection is up send
// upgradeRequest(); give every received chunk to receive(); write what it and tick() return; call heard() for each sonde being received.
// When the connection drops call lost(). mayConnect() says when to try again (backoff 30 s doubling to 10 min, back to 30 s only when the
// connection stayed Ready for kStableS: a broker that accepts and then drops keeps the backoff growing). The app must call lost() when the
// socket read times out with nothing received for 90 s (PINGREQ goes out every 30 s, so the silence threshold is 3x the keep-alive).
class PredictionFeed {
public:
    static constexpr size_t kMaxSerials = 8;        // subscriptions at once
    static constexpr double kIdleS = 600;           // a serial not heard for this long is unsubscribed
    static constexpr double kBackoffMinS = 30, kBackoffMaxS = 600;
    static constexpr uint16_t kKeepAliveS = 60;
    static constexpr double kStableS = 300;         // Ready for this long resets the backoff
    static constexpr double kRefusedS = 600;        // a serial the broker refused (SUBACK 0x80) is not subscribed again for this long
    static constexpr size_t kMaxMsg = 1u << 20;     // the reassembled MQTT stream and any MQTT remaining length

    // seed: random bytes from the system (client id and WebSocket masks); fixed in the tests
    explicit PredictionFeed(uint64_t seed);
    // "onair-" and 16 hex digits, fixed for the life of the object
    const std::string& clientId() const { return clientId_; }

    // ---- which sondes
    // The sonde `serial` is being received at nowS. false when it cannot be subscribed (a serial with characters of the topic syntax: empty,
    // '#', '+', '/', control characters, over 40 bytes), the broker refused it (SUBACK 0x80) less than kRefusedS ago, or the eight places are
    // taken (a serial already known always refreshes its time).
    bool heard(const std::string& serial, double nowS);
    // The serials with a place now, sorted.
    std::vector<std::string> wanted() const;

    // ---- the connection
    enum class State { Down, Handshake, MqttConnect, Ready };
    State state() const { return state_; }
    // The HTTP upgrade request (Sec-WebSocket-Protocol: mqtt); the state becomes Handshake. "" (and nothing changes) unless the state is Down.
    std::string upgradeRequest(const WssTarget& t, double nowS);
    // Received bytes. Returns the bytes to write back (CONNECT after the 101 answer, SUBSCRIBE after the CONNACK, pongs). false: the connection is
    // dead (bad handshake, WebSocket close, refused CONNACK, malformed data): close the socket and call lost().
    bool receive(const std::string& bytes, double nowS, std::string& toSend, std::string& err);
    // Housekeeping: the bytes to write (UNSUBSCRIBE of the serials idle for kIdleS, SUBSCRIBE of new ones, PINGREQ every half keep-alive).
    std::string tick(double nowS);
    // The connection is gone (or never came up): the state is Down and the next try waits the backoff.
    void lost(double nowS);
    bool mayConnect(double nowS) const { return state_ == State::Down && nowS >= nextTryS_; }
    double backoffS() const { return backoffS_; }
    // A clean close: DISCONNECT in a masked WebSocket frame, then lost() without growing the backoff. Empty when not connected.
    std::string close(double nowS);

    // ---- what arrived
    struct Prediction { std::string serial; std::vector<PathPoint> path; double receivedS = 0; };
    // The predictions received since the last call (only for serials still wanted), the newest per serial.
    std::vector<Prediction> take();

    // ---- the pieces, public for the tests
    static std::string topicFor(const std::string& serial) { return "prediction/" + serial; }
    static bool serialOk(const std::string& serial);
    std::string clientFrame(int opcode, const std::string& payload);   // a masked client frame, FIN set
    static std::string encodeUnsubscribe(uint16_t pid, const std::string& filter);

private:
    struct Sub { double heardS = 0; bool sent = false; uint16_t pid = 0; };
    bool onWsFrames(double nowS, std::string& toSend, std::string& err);
    bool onMqtt(double nowS, std::string& toSend, std::string& err);
    void expire(double nowS);
    std::string subscribeNew();
    std::string clientId_, wsKey_, in_, msg_;   // in_: bytes of the handshake / WebSocket frames; msg_: the MQTT stream the frames carry
    std::mt19937_64 rng_;
    State state_ = State::Down;
    std::map<std::string, Sub> subs_;
    std::map<std::string, double> refused_;   // serial -> time of the SUBACK 0x80
    std::vector<std::string> unsubPending_;
    std::vector<Prediction> got_;
    double nextTryS_ = 0, backoffS_ = kBackoffMinS, lastWriteS_ = 0, readySinceS_ = 0;
    uint16_t pid_ = 0;
};

}  // namespace sondepred
}  // namespace dect2
