// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Optional prediction sources (dect2/sonde/sonde_extpred.h): the Tawhiri API v1 URL and a saved answer (taken from the API docs), a message of
// the network prediction feed (reconstructed from the publisher's source), and the feed connection against a fake broker that speaks WebSocket
// frames and MQTT packets: handshake, CONNECT, subscriptions only for the serials being received (at most 8, never '#'), unsubscribe after
// 10 minutes unheard, the reconnect backoff. No network.
#include "dect2/sonde/sonde_extpred.h"
#include "dect2/integrations/mqtt.h"
#include "dect2/net/net_proto.h"
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::sondepred;
namespace mq = dect2::integrations::mqtt;

namespace {
std::string dataDir() {
#ifdef DECT2_SOURCE_DIR
    return std::string(DECT2_SOURCE_DIR) + "/tests/data/sonde/predict/";
#else
    return "tests/data/sonde/predict/";
#endif
}
std::string readFile(const std::string& p) { std::ifstream f(p, std::ios::binary); std::stringstream s; s << f.rdbuf(); return s.str(); }

// The broker's side: the MQTT packets inside the masked client frames written so far (every frame must be masked, FIN, binary or control).
struct Wire {
    std::vector<mq::Packet> pk;
    std::string mqtt;
    int frames = 0, pongs = 0;
    bool badFrame = false;
    void feed(const std::string& b) {
        size_t i = 0;
        while (i < b.size()) {
            if (i + 2 > b.size()) { badFrame = true; return; }
            const uint8_t b0 = (uint8_t)b[i], b1 = (uint8_t)b[i + 1];
            size_t n = b1 & 0x7f, h = 2;
            if (n == 126) { n = ((uint8_t)b[i + 2] << 8) | (uint8_t)b[i + 3]; h = 4; }
            if (!(b1 & 0x80) || !(b0 & 0x80) || i + h + 4 + n > b.size()) { badFrame = true; return; }
            const char* k = &b[i + h];
            std::string pay(n, 0);
            for (size_t j = 0; j < n; j++) pay[j] = char(b[i + h + 4 + j] ^ k[j & 3]);
            frames++;
            if ((b0 & 15) == 10) pongs++; else mqtt += pay;
            i += h + 4 + n;
        }
        for (;;) {
            mq::Packet p;
            const int u = mq::parsePacket(mqtt, p);
            if (u <= 0) break;
            mqtt.erase(0, (size_t)u);
            pk.push_back(p);
        }
    }
    std::vector<std::string> topics(uint8_t type) const {
        std::vector<std::string> v;
        for (const auto& p : pk) {
            if (p.type != type) continue;
            if (type == mq::SUBSCRIBE) { uint16_t id; std::string f; int q; if (mq::decodeSubscribe(p, id, f, q)) v.push_back(f); }
            else if (type == 10 && p.body.size() > 4) v.push_back(p.body.substr(4));   // UNSUBSCRIBE: pid, then the filter
        }
        return v;
    }
    int count(uint8_t type) const { int n = 0; for (const auto& p : pk) n += p.type == type; return n; }
    void clear() { pk.clear(); mqtt.clear(); frames = pongs = 0; }
};

std::string upgradeAnswer(const std::string& request) {
    const size_t k = request.find("Sec-WebSocket-Key: ");
    const std::string key = request.substr(k + 19, request.find("\r\n", k) - k - 19);
    return "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + netp::wsAcceptKey(key) +
           "\r\nSec-WebSocket-Protocol: mqtt\r\n\r\n";
}
std::string serverMqtt(const std::string& pkt) { return netp::wsFrame(2, pkt); }

std::string feedMsg(const std::string& serial) {
    std::string m = readFile(dataDir() + "feed_prediction_sample.json");
    const size_t a = m.find("V4620123");
    return m.replace(a, 8, serial);
}
}  // namespace

int main() {
    // ---- Tawhiri URL and answer
    {
        const std::string u = tawhiriUrl("http://my.server:8000/", 50.0, -0.5, 120, 1408489200, 5, 30000, 10);
        CHECK(u == "http://my.server:8000/api/v1/?profile=standard_profile&launch_latitude=50.00000&launch_longitude=359.50000&launch_datetime=2014-08-19T23:00:00Z&launch_altitude=120.0&ascent_rate=5.00&burst_altitude=30000.0&descent_rate=10.00",
              "url '%s'", u.c_str());
        CHECK(tawhiriUrl("https://t.example", 54.75, 25.25, 0, 1408489200, 5, 1, 5).find("launch_longitude=25.25000") != std::string::npos, "east longitude unchanged");
        double t = 0;
        CHECK(parseRfc3339("2014-08-20T00:39:59.53125Z", t) && std::fabs(t - 1408495199.53125) < 1e-6, "rfc3339 with fraction: %.5f", t);
        CHECK(parseRfc3339("2014-08-19T23:00:00+02:00", t) && t == 1408489200 - 7200, "rfc3339 with an offset");
        CHECK(!parseRfc3339("2014-08-19 23:00:00Z", t) && !parseRfc3339("2014-13-19T23:00:00Z", t) && !parseRfc3339("", t), "bad times refused");
        CHECK(formatRfc3339(1408489200.9) == "2014-08-19T23:00:00Z", "format");

        std::vector<PathPoint> path;
        std::string err;
        CHECK(parseTawhiri(readFile(dataDir() + "tawhiri_v1_sample.json"), path, err), "sample parses: %s", err.c_str());
        CHECK(path.size() == 5, "both stages, the shared point once: %zu points", path.size());
        bool ordered = true;
        for (size_t i = 1; i < path.size(); i++) ordered = ordered && path[i].unixT > path[i - 1].unixT;
        CHECK(ordered && path.front().altM == 0 && path.front().unixT == 1408489200 && std::fabs(path.back().altM - 69.78466) < 1e-3, "time order, first and last point");
        CHECK(std::fabs(path[2].altM - 29997.65625) < 1e-6 && path[3].altM == 12000, "the burst is the top of the path");
        const ForecastWinds w = windsFromPath(path, "your Tawhiri server");
        CHECK(!w.empty() && w.source == "your Tawhiri server" && w.cols[0].levels[0].size() >= 2, "windsFromPath takes the path");

        std::vector<PathPoint> p2;
        const std::string wrap = R"({"prediction":[{"stage":"ascent","trajectory":[{"altitude":0,"datetime":"2020-01-01T00:00:00Z","latitude":10,"longitude":359.9},
            {"altitude":100,"datetime":"2020-01-01T00:01:00Z","latitude":10,"longitude":0.1}]}]})";
        CHECK(parseTawhiri(wrap, p2, err) && p2.size() == 2 && std::fabs(p2[0].lon + 0.1) < 1e-9 && p2[1].lon == 0.1, "longitude 0..360 comes back as -180..180");
        CHECK(!parseTawhiri(R"({"error":{"type":"RequestException","description":"Launch latitude must be between -90 and 90"},"metadata":{}})", p2, err) &&
                  err.find("Launch latitude") != std::string::npos, "error fragment: %s", err.c_str());
        CHECK(!parseTawhiri("<html>502</html>", p2, err) && !err.empty(), "not JSON");
        CHECK(!parseTawhiri(R"({"prediction":[{"stage":"ascent","trajectory":[]}]})", p2, err), "no points");
        CHECK(!parseTawhiri(R"({"prediction":[{"stage":"ascent","trajectory":[{"altitude":0,"datetime":"bad","latitude":1,"longitude":1},
            {"altitude":0,"datetime":"2020-01-01T00:00:00Z","latitude":1,"longitude":1}]}]})", p2, err), "unusable points are skipped, one left is too few");
        // a huge or NaN longitude (or latitude/altitude) must neither hang nor survive
        const std::string huge = R"({"prediction":[{"stage":"ascent","trajectory":[{"altitude":0,"datetime":"2020-01-01T00:00:00Z","latitude":10,"longitude":1e300},
            {"altitude":100,"datetime":"2020-01-01T00:01:00Z","latitude":10,"longitude":1},{"altitude":200,"datetime":"2020-01-01T00:02:00Z","latitude":10,"longitude":2},
            {"altitude":1e9,"datetime":"2020-01-01T00:03:00Z","latitude":10,"longitude":2},{"altitude":5,"datetime":"2020-01-01T00:04:00Z","latitude":99,"longitude":2}]}]})";
        CHECK(parseTawhiri(huge, p2, err) && p2.size() == 2, "Tawhiri: lon 1e300, alt 1e9 and lat 99 are dropped without hanging");
    }

    // ---- a feed message
    {
        std::string serial, err;
        std::vector<PathPoint> path;
        CHECK(parseFeedPrediction(readFile(dataDir() + "feed_prediction_sample.json"), serial, path, err), "feed sample parses: %s", err.c_str());
        CHECK(serial == "V4620123" && path.size() == 4 && path[0].unixT == 1797746411 && path[0].lat == 54.69 && path[0].lon == 25.28 && path[0].altM == 14230.5 &&
                  path[3].altM == 262 && path[3].lon == 26.23, "the path of the message");
        CHECK(!windsFromPath(path, "network prediction").empty(), "usable as a wind source");
        const std::string odd = R"({"serial":"X1","data":[{"time":30,"lat":2,"lon":2,"alt":5},{"time":10,"lat":1,"lon":1,"alt":50},{"time":20,"lat":"x","lon":1,"alt":9},{"time":20,"lat":1.5,"lon":181,"alt":20}]})";
        CHECK(parseFeedPrediction(odd, serial, path, err) && path.size() == 3 && path[0].unixT == 10 && path[1].unixT == 20 && path[2].unixT == 30 && path[1].lon == -179,
              "out of order points sorted, a bad one skipped, longitude wrapped");
        CHECK(!parseFeedPrediction(R"({"data":[]})", serial, path, err) && !parseFeedPrediction(R"({"serial":"X","data":[{"time":1,"lat":1,"lon":1,"alt":1}]})", serial, path, err) &&
                  !parseFeedPrediction("nope", serial, path, err) && !parseFeedPrediction(R"({"serial":"X"})", serial, path, err), "no serial, one point, not JSON, no data");
        CHECK(serial.empty() && path.empty(), "outputs cleared on failure");
    {
        std::string serial, err;
        std::vector<PathPoint> path;
        CHECK(!parseFeedPrediction(R"({"serial":"X","data":[{"time":1,"lat":1,"lon":1e300,"alt":1},{"time":2,"lat":1,"lon":1,"alt":1}]})", serial, path, err),
              "feed: lon 1e300 is dropped (leaving one point) and returns quickly");
        CHECK(!parseFeedPrediction(R"({"serial":"X","data":[{"time":1,"lat":1,"lon":NaN,"alt":1},{"time":2,"lat":1,"lon":1,"alt":1}]})", serial, path, err),
              "feed: lon NaN is refused");
        CHECK(!parseFeedPrediction(R"({"serial":"X","data":[{"time":1,"lat":1,"lon":400,"alt":1},{"time":2,"lat":1,"lon":1,"alt":2e6}]})", serial, path, err),
              "feed: lon 400 and alt 2e6 are dropped");
    }
    }

    // ---- the WSS address
    {
        WssTarget t;
        CHECK(parseWssUrl("wss://ws-reader.v2.sondehub.org/", t) && t.host == "ws-reader.v2.sondehub.org" && t.port == 443 && t.path == "/", "plain address");
        CHECK(parseWssUrl(" \"wss://h.example:8443/mqtt?x=1\"\n", t) && t.host == "h.example" && t.port == 8443 && t.path == "/mqtt?x=1", "port, path, quotes and white space");
        CHECK(!parseWssUrl("ws://h.example/", t) && !parseWssUrl("https://h.example/", t) && !parseWssUrl("wss://", t) && !parseWssUrl("wss://h:99999/", t) && !parseWssUrl("", t), "refused");
    }

    // ---- the feed connection
    {
        PredictionFeed f(1234);
        PredictionFeed g(99);
        CHECK(f.clientId().compare(0, 6, "onair-") == 0 && f.clientId().size() == 22 && f.clientId().find_first_not_of("0123456789abcdef", 6) == std::string::npos &&
                  f.clientId() != g.clientId(), "client id '%s'", f.clientId().c_str());
        CHECK(!f.heard("", 0) && !f.heard("#", 0) && !f.heard("a/b", 0) && !f.heard("a+b", 0) && !f.heard("a b", 0) && f.wanted().empty(), "serials with topic syntax refused");
        CHECK(f.mayConnect(0), "may connect at the start");

        WssTarget tg; tg.host = "ws.example"; tg.path = "/";
        double now = 1000;
        f.heard("S1", now); f.heard("S2", now);
        const std::string req = f.upgradeRequest(tg, now);
        CHECK(req.find("Upgrade: websocket") != std::string::npos && req.find("Sec-WebSocket-Protocol: mqtt") != std::string::npos && req.find("Host: ws.example\r\n") != std::string::npos, "upgrade request");
        CHECK(!f.mayConnect(now), "not while connecting");

        Wire w;
        std::string out, err;
        // a wrong accept key is refused
        {
            PredictionFeed h(5);
            h.upgradeRequest(tg, 0);
            CHECK(!h.receive("HTTP/1.1 101 Switching Protocols\r\nSec-WebSocket-Accept: AAAA\r\n\r\n", 0, out, err) && !err.empty(), "wrong accept key");
            PredictionFeed h2(6);
            h2.upgradeRequest(tg, 0);
            CHECK(!h2.receive("HTTP/1.1 403 Forbidden\r\n\r\n", 0, out, err) && err.find("403") != std::string::npos, "403: %s", err.c_str());
        }
        // the answer arrives in two pieces; CONNECT follows
        const std::string ans = upgradeAnswer(req);
        CHECK(f.receive(ans.substr(0, 20), now, out, err) && out.empty() && f.state() == PredictionFeed::State::Handshake, "half an answer: wait");
        CHECK(f.receive(ans.substr(20), now, out, err) && f.state() == PredictionFeed::State::MqttConnect, "handshake done: %s", err.c_str());
        w.feed(out);
        CHECK(!w.badFrame && w.count(mq::CONNECT) == 1, "CONNECT sent in a masked frame");
        mq::ConnectOpts co;
        CHECK(mq::decodeConnect(w.pk[0].body, co) && co.clientId == f.clientId() && co.cleanSession && co.user.empty(), "CONNECT: client id, clean session, no user");
        w.clear();
        // CONNACK: the two subscriptions
        CHECK(f.receive(serverMqtt(mq::encodeConnack(false, 0)), now, out, err) && f.state() == PredictionFeed::State::Ready, "CONNACK: %s", err.c_str());
        w.feed(out);
        std::set<std::string> subs;
        for (const auto& t : w.topics(mq::SUBSCRIBE)) subs.insert(t);
        CHECK(!w.badFrame && subs == std::set<std::string>({"prediction/S1", "prediction/S2"}), "subscribed to the two serials only (%zu)", subs.size());
        // the SUBACKs and a message for S1, one for an unknown serial, one badly formed
        std::string in = serverMqtt(mq::encodeSuback(1, 0)) + serverMqtt(mq::encodeSuback(2, 0));
        mq::Publish pb; pb.topic = "prediction/S1"; pb.payload = feedMsg("S1");
        in += serverMqtt(mq::encodePublish(pb));
        pb.topic = "prediction/S9"; pb.payload = feedMsg("S9");
        in += serverMqtt(mq::encodePublish(pb));
        pb.topic = "prediction/S2"; pb.payload = "not json";
        in += serverMqtt(mq::encodePublish(pb));
        pb.topic = "prediction/S2"; pb.payload = feedMsg("S3");   // serial differs from the topic
        in += serverMqtt(mq::encodePublish(pb));
        // split into odd pieces: the stream must reassemble
        out.clear();
        for (size_t i = 0; i < in.size(); i += 37) { std::string o; CHECK(f.receive(in.substr(i, 37), now, o, err), "stream piece: %s", err.c_str()); out += o; }
        const auto got = f.take();
        CHECK(got.size() == 1 && got[0].serial == "S1" && got[0].path.size() == 4 && got[0].receivedS == now, "only the wanted, well formed message is kept (%zu)", got.size());
        CHECK(f.take().empty(), "take empties the list");
        // a ping from the server is answered with a pong
        w.clear();
        CHECK(f.receive(netp::wsFrame(9, "hi"), now, out, err), "ping ok");
        w.feed(out);
        CHECK(w.pongs == 1, "pong");

        // never more than 8
        for (int i = 0; i < 12; i++) f.heard("T" + std::to_string(i), now);
        CHECK(f.wanted().size() == 8 && !f.heard("T11", now) && f.heard("S1", now), "at most 8 serials, a known one still refreshes");
        w.clear();
        out = f.tick(now + 1);
        w.feed(out);
        bool hash = false, onlyPred = true;
        for (const auto& t : w.topics(mq::SUBSCRIBE)) { hash = hash || t.find('#') != std::string::npos; onlyPred = onlyPred && t.compare(0, 11, "prediction/") == 0; }
        CHECK(w.count(mq::SUBSCRIBE) == 6 && !hash && onlyPred, "six new subscriptions, no wildcard (%d)", w.count(mq::SUBSCRIBE));

        // the idle ones: S1 kept alive, the rest unheard for more than 10 minutes
        w.clear();
        now += 700;
        f.heard("S1", now - 1);
        out = f.tick(now);
        w.feed(out);
        std::set<std::string> un;
        for (const auto& t : w.topics(10)) un.insert(t);
        CHECK(un.size() == 7 && !un.count("prediction/S1") && un.count("prediction/S2") && f.wanted() == std::vector<std::string>({"S1"}), "seven unsubscribed after 10 minutes unheard (%zu)", un.size());
        CHECK(f.heard("U1", now) && f.wanted().size() == 2, "places are free again");
        // a keep-alive ping after half the keep-alive time of silence
        w.clear();
        now += 1;
        f.tick(now);   // flush the subscription of U1
        w.clear();
        CHECK(f.tick(now + 10).empty(), "no ping before 30 s");
        w.feed(f.tick(now + 31));
        CHECK(w.count(mq::PINGREQ) == 1, "ping after 30 s");

        // backoff: 30 s, doubling to 10 min, reset by a CONNACK
        f.lost(now);
        CHECK(!f.mayConnect(now + 29) && f.mayConnect(now + 30) && f.backoffS() == 60, "first wait 30 s");
        double expect[] = {60, 120, 240, 480, 600, 600};
        bool bo = true;
        for (double e : expect) { const double t0 = now; f.upgradeRequest(tg, t0); f.lost(t0); bo = bo && !f.mayConnect(t0 + e - 1) && f.mayConnect(t0 + e); }
        CHECK(bo && f.backoffS() == 600, "backoff doubles to 10 minutes and stays");
        {
            const std::string r2 = f.upgradeRequest(tg, now);
            std::string o;
            CHECK(f.receive(upgradeAnswer(r2), now, o, err), "second connection: %s", err.c_str());
            CHECK(f.receive(serverMqtt(mq::encodeConnack(false, 0)), now, o, err) && f.backoffS() == 600, "a CONNACK alone does not reset the backoff");
            Wire w2; w2.feed(o);
            CHECK(w2.count(mq::SUBSCRIBE) == 2, "the wanted serials are subscribed again (%d)", w2.count(mq::SUBSCRIBE));
            // a refused CONNACK
            PredictionFeed r(8);
            std::string o2;
            r.receive(upgradeAnswer(r.upgradeRequest(tg, 0)), 0, o2, err);
            CHECK(!r.receive(serverMqtt(mq::encodeConnack(false, 5)), 0, o2, err) && err.find("refused") != std::string::npos, "refused CONNACK: %s", err.c_str());
            // a WebSocket close
            CHECK(!f.receive(netp::wsFrame(8, std::string("\x03\xe8", 2)), now, o, err), "close frame ends the connection");
            // Ready for 5 minutes: the next wait is back to 30 s
            f.lost(now + 300);
            CHECK(!f.mayConnect(now + 300 + 29) && f.mayConnect(now + 300 + 30) && f.backoffS() == 60, "stable for 5 minutes resets the backoff");
            // a clean close sends DISCONNECT and does not grow the backoff
            PredictionFeed c(9);
            c.heard("Z", 0);
            std::string oc;
            c.receive(upgradeAnswer(c.upgradeRequest(tg, 0)), 0, oc, err);
            c.receive(serverMqtt(mq::encodeConnack(false, 0)), 0, oc, err);
            Wire w3; w3.feed(c.close(5));
            CHECK(w3.count(mq::DISCONNECT) == 1 && c.state() == PredictionFeed::State::Down && c.mayConnect(5) && c.backoffS() == 30, "clean close");
        }

        // ---- fix round 1
        auto toReady = [&](PredictionFeed& p, double t0) {
            std::string o3, e3;
            p.receive(upgradeAnswer(p.upgradeRequest(tg, t0)), t0, o3, e3);
            p.receive(serverMqtt(mq::encodeConnack(false, 0)), t0, o3, e3);
        };
        {   // a broker that accepts and drops: the retry delays keep growing
            PredictionFeed b(11);
            double t0 = 0;
            bool grows = true;
            for (double d : {30.0, 60.0, 120.0, 240.0}) {
                toReady(b, t0);
                b.lost(t0 + 10);
                grows = grows && !b.mayConnect(t0 + 10 + d - 1) && b.mayConnect(t0 + 10 + d);
                t0 += 10 + d;
            }
            CHECK(grows && b.backoffS() == 480, "connect, CONNACK, drop within 1 min: the delays grow 30, 60, 120, 240 (%g)", b.backoffS());
        }
        {   // a refused subscription is not repeated for 10 minutes
            PredictionFeed r(12);
            std::string o4, e4;
            r.heard("R1", 0);
            toReady(r, 0);
            CHECK(r.receive(serverMqtt(mq::encodeSuback(1, 0x80)), 0, o4, e4) && r.wanted().empty(), "SUBACK 0x80 removes the serial");
            Wire wr;
            bool refusedAll = true;
            for (int t0 = 1; t0 <= 300; t0++) { refusedAll = refusedAll && !r.heard("R1", t0); wr.feed(r.tick(t0)); }
            CHECK(refusedAll && wr.count(mq::SUBSCRIBE) == 0 && r.wanted().empty(), "no SUBSCRIBE for 5 minutes after the refusal (%d)", wr.count(mq::SUBSCRIBE));
            CHECK(!r.heard("R1", 599), "still refused at 599 s");
            CHECK(r.heard("R1", 600), "allowed again after 10 minutes");
            wr.feed(r.tick(600));
            wr.feed(r.tick(601));
            CHECK(wr.count(mq::SUBSCRIBE) == 1 && wr.topics(mq::SUBSCRIBE)[0] == "prediction/R1", "exactly one SUBSCRIBE after the cooldown (%d)", wr.count(mq::SUBSCRIBE));
        }
        {   // the server base
            CHECK(!tawhiriBaseAllowed("") && !tawhiriBaseAllowed("ftp://t.example") && !tawhiriBaseAllowed("t.example:8000") && !tawhiriBaseAllowed("https://api.v2.sondehub.org") &&
                      !tawhiriBaseAllowed("https://predict.cusf.co.uk/") && !tawhiriBaseAllowed("HTTP://Predict.CUSF.co.uk:80/api") && !tawhiriBaseAllowed("https://x.sondehub.org/") &&
                      !tawhiriBaseAllowed("https://u@api.v2.sondehub.org:443/") && !tawhiriBaseAllowed("https://"), "empty, ftp://, no scheme and the public service refused");
            CHECK(tawhiriBaseAllowed("http://192.168.1.10:8000") && tawhiriBaseAllowed("https://tawhiri.example.org") && tawhiriBaseAllowed("http://localhost:8000/") &&
                      tawhiriBaseAllowed("https://notsondehub.org"), "a private or own server allowed");
            CHECK(tawhiriUrl("https://api.v2.sondehub.org", 50, 10, 0, 1408489200, 5, 30000, 10).empty() && tawhiriUrl("", 50, 10, 0, 1408489200, 5, 30000, 10).empty() &&
                      tawhiriUrl("ftp://t.example", 50, 10, 0, 1408489200, 5, 30000, 10).empty(), "tawhiriUrl gives nothing for a refused base");
        }
        {   // longitude rounding and non-finite input
            const std::string u = tawhiriUrl("https://t.example", 50, -1e-6, 0, 1408489200, 5, 30000, 10);
            CHECK(u.find("launch_longitude=0.00000&") != std::string::npos, "a tiny negative longitude prints 0, not 360: %s", u.c_str());
            CHECK(tawhiriUrl("https://t.example", 50, -1e-5, 0, 1408489200, 5, 30000, 10).find("launch_longitude=359.99999&") != std::string::npos, "-1e-5 stays 359.99999");
            const double nan = std::nan(""), inf = INFINITY;
            CHECK(tawhiriUrl("https://t.example", nan, 1, 0, 1408489200, 5, 30000, 10).empty() && tawhiriUrl("https://t.example", 1, inf, 0, 1408489200, 5, 30000, 10).empty() &&
                      tawhiriUrl("https://t.example", 1, 1, nan, 1408489200, 5, 30000, 10).empty() && tawhiriUrl("https://t.example", 1, 1, 0, -inf, 5, 30000, 10).empty(),
                  "NaN or inf latitude, longitude, altitude or time gives nothing");
        }
        {   // the size caps
            PredictionFeed c1(13), c2(14);
            toReady(c1, 0);
            toReady(c2, 0);
            std::string o5, e5;
            std::string head(1, '\x30');
            mq::putVarInt(head, 1u << 20);
            CHECK(c1.receive(netp::wsFrame(2, head + std::string(400000, 'x')), 0, o5, e5) && c1.receive(netp::wsFrame(0, std::string(400000, 'x')), 0, o5, e5), "800 KB of one packet is still fine");
            CHECK(!c1.receive(netp::wsFrame(0, std::string(400000, 'x')), 0, o5, e5) && !e5.empty(), "the reassembled message is capped at 1 MiB: %s", e5.c_str());
            c1.lost(1);
            CHECK(c1.state() == PredictionFeed::State::Down, "lost after the cap");
            e5.clear();
            CHECK(!c2.receive(netp::wsFrame(2, std::string("\x30\xff\xff\xff\x7f", 5)), 0, o5, e5) && e5.find("too big") != std::string::npos, "an MQTT remaining length over 1 MiB: %s", e5.c_str());
        }
        {   // upgradeRequest only when Down
            PredictionFeed u(15);
            CHECK(!u.upgradeRequest(tg, 0).empty() && u.state() == PredictionFeed::State::Handshake, "first request");
            CHECK(u.upgradeRequest(tg, 1).empty() && u.state() == PredictionFeed::State::Handshake, "none while in Handshake");
            PredictionFeed u2(16);
            toReady(u2, 0);
            CHECK(u2.upgradeRequest(tg, 1).empty() && u2.state() == PredictionFeed::State::Ready, "none while Ready");
            u2.lost(2);
            CHECK(!u2.upgradeRequest(tg, 40).empty(), "again after lost()");
        }
    }
    return testSummary("sonde_extpred");
}
