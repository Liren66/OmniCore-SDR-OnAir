// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CATS balloon reports to SondeHub (net/cats_report.h, #1042) against a FAKE server on localhost, never the real one. The clock is a number the
// test passes in, so nothing here depends on how fast the machine is: the exact requests of a decoded packet, repeats, the upload interval,
// retries after a lost connection and a busy server, what is never sent, and the way from the receiver (radio or recording) to the upload.
#include "dect2/cats/cats.h"
#include "dect2/cats/cats_rx.h"
#include "dect2/cats/cats_tel.h"
#include "dect2/common/timecompat.h"
#include "dect2/net/cats_report.h"
#include "dect2/net/felinet.h"
#include "../../core/src/net/tcp_client.h"
#include "../common/test_util.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;

struct Req { std::string head, body; };
struct FakeServer {
    sock_t ls = kBadSock; int port = 0;
    std::mutex mu; std::vector<Req> reqs;
    std::function<int(const Req&)> answer;   // the status code, 0: closes the connection without an answer
    std::string text = "^v^ telm logged";
    std::atomic<bool> quit{false};
    std::thread th;
    bool start() {
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 8) != 0) return false;
        socklen_t l = sizeof a; getsockname(ls, (sockaddr*)&a, &l); port = ntohs(a.sin_port);
        sockSetNonBlocking(ls, true);
        th = std::thread([this] { run(); });
        return true;
    }
    void run() {
        while (!quit.load()) {
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) { std::this_thread::sleep_for(std::chrono::milliseconds(2)); continue; }
            sockSetNonBlocking(c, false);
            std::string in; char b[4096]; size_t hend = std::string::npos, need = 0;
            while (hend == std::string::npos || in.size() < hend + 4 + need) {
                const long long k = sockRecv(c, b, sizeof b);
                if (k <= 0) break;
                in.append(b, (size_t)k);
                if (hend == std::string::npos && (hend = in.find("\r\n\r\n")) != std::string::npos) {
                    const size_t cl = in.find("Content-Length: ");
                    need = cl < hend ? (size_t)std::atol(in.c_str() + cl + 16) : 0;
                }
            }
            Req r;
            if (hend != std::string::npos) { r.head = in.substr(0, hend + 2); r.body = in.substr(hend + 4); }
            int code; std::string t;
            { std::lock_guard<std::mutex> l(mu); reqs.push_back(r); code = answer ? answer(r) : 200; t = text; }
            if (code) {
                const std::string out = "HTTP/1.1 " + std::to_string(code) + " X\r\nContent-Length: " + std::to_string(t.size()) + "\r\nConnection: close\r\n\r\n" + t;
                sockSendAll(c, out.data(), out.size());
            }
            sockClose(c);
        }
    }
    std::vector<Req> take() { std::lock_guard<std::mutex> l(mu); std::vector<Req> v; v.swap(reqs); return v; }
    void set(std::function<int(const Req&)> f, const std::string& t = "ok") { std::lock_guard<std::mutex> l(mu); answer = std::move(f); text = t; }
    std::string url() const { return "http://127.0.0.1:" + std::to_string(port); }
    void stop() { quit = true; if (th.joinable()) th.join(); if (ls != kBadSock) sockClose(ls); }
};

static bool has(const std::string& s, const std::string& x) { return s.find(x) != std::string::npos; }
static size_t count(const std::string& s, const std::string& x) { size_t n = 0; for (size_t p = 0; (p = s.find(x, p)) != std::string::npos; p++) n++; return n; }
static bool isTelemetry(const Req& r) { return r.head.rfind("PUT /amateur/telemetry HTTP/1.1\r\n", 0) == 0; }
static bool isListener(const Req& r) { return r.head.rfind("PUT /amateur/listeners HTTP/1.1\r\n", 0) == 0; }

constexpr double kWall = 1767225605.25;   // 2026-01-01 00:00:05.25
struct Opt { const char* call = "VE3KCN"; int icon = 13; bool time = true, gps = true; double lat = 52.25, lon = -1.5; std::vector<uint8_t> route; std::string text = "test balloon"; uint64_t unixTime = 1767225600; };
static std::vector<uint8_t> whiskers(const Opt& o) {
    cats::Builder b;
    b.addId(o.call, 11, o.icon);
    if (o.time) b.addTime(o.unixTime);
    if (o.gps) b.addGps(o.lat, o.lon, 30128.0, 5, 90.0, 12.5);
    b.addComment(o.text);
    b.semi.insert(b.semi.end(), o.route.begin(), o.route.end());
    return b.semi;
}
// over the air format and back, as the receiver gets it
static cats::Packet packet(const Opt& o = Opt()) {
    cats::Packet p;
    CHECK(cats::decodeBody(cats::encodeBody(whiskers(o)), p), "the test packet decodes");
    return p;
}
static SondeHubStation station() { SondeHubStation s; s.set = true; s.lat = 54.6872; s.lon = 25.2797; s.altM = 112; return s; }
static catsreport::Config config(const FakeServer& f) { catsreport::Config c; c.enabled = true; c.call = "LY1ABC-10"; c.server = f.url(); return c; }

static void testRequests(FakeServer& f) {
    catsreport::Reporter r;
    r.configure(config(f)); r.setStation(station());
    r.step(0);
    CHECK(f.take().empty(), "nothing is sent before a balloon is heard");
    r.submit(packet(), kWall, 0);
    r.step(0);
    const std::vector<Req> q = f.take();
    CHECK(q.size() == 2 && isListener(q[0]) && isTelemetry(q[1]), "the station record, then the report (%zu requests)", q.size());
    if (q.size() != 2) return;
    const std::string v = sondehub::softwareVersion(), who = "\"software_name\":\"OnAir-SDR\",\"software_version\":\"" + v + "\",\"uploader_callsign\":\"LY1ABC-10\"";
    CHECK(q[0].body == "{" + who + ",\"uploader_position\":[54.68720,25.27970,112.0],\"mobile\":false}", "station record %s", q[0].body.c_str());
    CHECK(q[1].body == "[{" + who + ",\"time_received\":\"2026-01-01T00:00:05.250000Z\",\"payload_callsign\":\"VE3KCN-11\",\"datetime\":\"2026-01-01T00:00:00.000000Z\","
          "\"lat\":52.250000,\"lon\":-1.500000,\"alt\":30128.0,\"vel_h\":12.50,\"heading\":90.0,\"modulation\":\"CATS\",\"baud_rate\":9600,\"uploader_position\":[54.68720,25.27970,112.0]}]", "report %s", q[1].body.c_str());
    for (const Req& x : q) CHECK(has(x.head, "Content-Type: application/json\r\n") && has(x.head, "User-Agent: OnAir-SDR/" + v + "\r\n") && !has(x.head, "Content-Encoding"), "headers %s", x.head.c_str());
    CHECK(r.status().sent == 1 && r.status().connected && r.status().lastError.empty() && r.lastJson() == q[1].body, "counted as sent");

    // the station record again only after 6 hours or with another position
    Opt o; o.text = "2"; r.submit(packet(o), kWall, 100); r.step(100);
    std::vector<Req> n = f.take();
    CHECK(n.size() == 1 && isTelemetry(n[0]), "no second station record");
    SondeHubStation moved = station(); moved.lat = 55; r.setStation(moved);
    o.text = "3"; r.submit(packet(o), kWall, 200); r.step(200);
    n = f.take();
    CHECK(n.size() == 2 && isListener(n[0]) && has(n[0].body, "[55.00000,") && has(n[1].body, "[55.00000,"), "a new position goes out");
    o.text = "4"; r.submit(packet(o), kWall, 200 + 6 * 3600); r.step(200 + 6 * 3600);
    CHECK(f.take().size() == 2, "the station record every 6 hours");
}

static void testRepeatsAndRate(FakeServer& f) {
    catsreport::Reporter r;
    r.configure(config(f)); r.setStation(station());
    const cats::Packet p = packet();
    r.submit(p, kWall, 0); r.submit(p, kWall, 1);
    Opt digi; digi.route = {4, 10, 3, 'V', 'E', '2', 'D', 'E', 'F', 0xFF, 7, 0};   // the same packet through a digipeater
    r.submit(packet(digi), kWall, 2);
    r.step(2);
    std::vector<Req> q = f.take();
    CHECK(q.size() == 2 && count(q[1].body, "payload_callsign") == 1 && r.status().duplicates == 2, "one report of three copies (%llu repeats)", (unsigned long long)r.status().duplicates);
    r.submit(p, kWall, 29.9);
    r.step(29.9);
    CHECK(f.take().empty() && r.status().duplicates == 3, "still a repeat after 29.9 s");
    r.submit(p, kWall, 30);
    r.step(30);
    CHECK(f.take().size() == 1 && r.status().sent == 2, "a new report after 30 s");
    // a packet every second for a minute: one upload in 15 s, every packet once
    size_t uploads = 0, reports = 0;
    for (int i = 0; i < 60; i++) {
        Opt o; o.text = "n" + std::to_string(i);
        r.submit(packet(o), kWall + i, 100 + i);
        r.step(100 + i);
        for (const Req& x : f.take()) { uploads += isTelemetry(x); reports += count(x.body, "payload_callsign"); }
    }
    CHECK(uploads == 4 && reports == 46, "4 uploads a minute with 1 + 15 + 15 + 15 reports (%zu, %zu)", uploads, reports);
    // off and on again is no way around the interval
    catsreport::Config off = config(f); off.enabled = false;
    r.configure(off); r.configure(config(f));
    r.submit(p, kWall, 159.5); r.step(159.5);
    CHECK(f.take().empty(), "the interval counts across off and on");
    r.step(160);
    CHECK(f.take().size() == 2, "sent when the interval is over");
}

static void testReconnect(FakeServer& f) {
    catsreport::Reporter r;
    r.configure(config(f)); r.setStation(station());
    int n = 0;
    f.set([&n](const Req& q) { if (!isTelemetry(q)) return 200; n++; return n == 1 ? 0 : n == 2 ? 503 : 200; });   // the connection breaks, then busy, then fine
    r.submit(packet(), kWall, 0);
    r.step(0);
    std::vector<Req> q = f.take();
    CHECK(q.size() == 2 && !r.status().connected && !r.status().lastError.empty() && r.status().sent == 0, "the connection broke (%zu requests)", q.size());
    const std::string first = q.empty() ? "" : q.back().body;
    Opt o; o.text = "later"; r.submit(packet(o), kWall, 5);
    r.step(29); CHECK(f.take().empty(), "waits 30 s");
    r.step(30); q = f.take();
    CHECK(q.size() == 1 && q[0].body == first && has(r.status().lastError, "503"), "the same report again, busy: %s", r.status().lastError.c_str());
    r.step(89); CHECK(f.take().empty(), "then waits 60 s");
    r.step(90); q = f.take();
    CHECK(q.size() == 1 && q[0].body == first && r.status().sent == 1 && r.status().connected && r.status().lastError.empty(), "taken at the third try");
    r.step(105); q = f.take();
    CHECK(q.size() == 1 && r.status().sent == 2 && r.status().dropped == 0, "what was heard meanwhile follows");
    // busy for good: five tries, then given up
    f.set([](const Req& x) { return isTelemetry(x) ? 500 : 200; });
    o.text = "never"; r.submit(packet(o), kWall, 200);
    size_t tries = 0;
    for (double t = 200; t < 5000; t += 5) { r.step(t); for (const Req& x : f.take()) tries += isTelemetry(x); }
    CHECK(tries == 5 && r.status().dropped == 1, "five tries (%zu)", tries);
    // a refusal is final and its text shown; a refused report in a 2xx answer is not counted as sent
    f.set([](const Req&) { return 400; }, "{\"message\":\"bad data\"}");
    o.text = "refused"; r.submit(packet(o), kWall, 6000); r.step(6000);
    CHECK(f.take().size() == 1 && r.status().dropped == 2 && has(r.status().lastError, "HTTP 400: bad data"), "refused: %s", r.status().lastError.c_str());
    r.step(7000); CHECK(f.take().empty(), "and not sent again");
    f.set([](const Req&) { return 202; }, "{\"message\":\"some payloads could not be processed\",\"errors\":[{\"error_message\":\"no\"}]}");
    o.text = "a"; r.submit(packet(o), kWall, 8000); o.text = "b"; r.submit(packet(o), kWall, 8000); r.step(8000);
    f.take();
    CHECK(r.status().sent == 3 && r.status().dropped == 3 && has(r.status().lastError, "could not be processed"), "one of two refused");
    f.set(nullptr);
}

static void testNeverSent(FakeServer& f) {
    const auto quiet = [&](const catsreport::Config& c, const SondeHubStation& s, const cats::Packet& p, const char* why, const char* what) {
        catsreport::Reporter r;
        r.configure(c); r.setStation(s);
        r.submit(p, kWall, 0); r.step(0); r.step(1000);
        CHECK(f.take().empty() && r.status().sent == 0, "%s: nothing is sent", what);
        CHECK(r.status().skipWhy == why, "%s: %s", what, r.status().skipWhy.c_str());
    };
    const catsreport::Config on = config(f);
    CHECK(!catsreport::Config().enabled && catsreport::Config().server == "https://api.v2.sondehub.org", "off by default");
    catsreport::Config c = on; c.enabled = false; quiet(c, station(), packet(), "", "off");
    c = on; c.call = ""; quiet(c, station(), packet(), "needs your callsign", "no callsign");
    c.call = "  "; quiet(c, station(), packet(), "needs your callsign", "blank callsign");
    quiet(on, SondeHubStation(), packet(), "needs your station position", "no station position");
    cats::Packet p = packet(); p.dataFecOk = false; quiet(on, station(), p, "checksum wrong", "bad checksum");
    Opt o; o.gps = false; quiet(on, station(), packet(o), "no position", "no position");
    o = Opt(); o.lat = 0; o.lon = 0; quiet(on, station(), packet(o), "no position", "position 0, 0");
    o = Opt(); o.icon = 2; quiet(on, station(), packet(o), "not a balloon (its icon)", "a car");
    o = Opt(); o.call = "N0CALL"; quiet(on, station(), packet(o), "no callsign", "N0CALL");
    o = Opt(); o.call = "VE3\x01\xC3"; quiet(on, station(), packet(o), "no callsign", "bytes that are no text");
    o = Opt(); o.unixTime = 1767225600 - 86400; quiet(on, station(), packet(o), "its time is more than an hour from the clock", "an old packet");
    p = packet(); p.altM = INFINITY; quiet(on, station(), p, "altitude out of range", "altitude");
    // the packet as our own gateway passes it on, and one another gateway sent out again
    std::vector<uint8_t> w;
    CHECK(felinet::igateForm(whiskers(Opt()), "LY1ABC", 0, w), "gateway form");
    w.resize(w.size() - 2);
    p = cats::Packet(); CHECK(cats::parseWhiskers(w.data(), w.size(), p), "parses");
    quiet(on, station(), p, "came over the Internet", "back from the network");
    o = Opt(); o.route = {4, 7, 3, 0xFE, 'M', 'E', 0xFF, 1, 0}; quiet(on, station(), packet(o), "came over the Internet", "internet hop first");
    o.route = {4, 4, 3, 'M', 'E', 0xFF}; quiet(on, station(), packet(o), "came over the Internet", "a broken route");
    o.route = {4, 6, 3, 'M', 'E', 0xFF, 0xFE, 0xFE};   // SSID 254 and a report byte of 254 are no internet hops
    CHECK(felinet::heardOnAirOnly(packet(o).raw), "0xFE inside a hop");
    // no time in the packet: when it was received
    o = Opt(); o.time = false;
    CHECK(has(catsreport::reportJson(on, station(), packet(o), kWall), "\"datetime\":\"2026-01-01T00:00:05.250000Z\""), "a packet without a time");
    // switched off while a report waits: it is forgotten
    catsreport::Reporter r;
    r.configure(on); r.setStation(station()); r.submit(packet(), kWall, 0);
    r.configure(c = [&] { catsreport::Config x = on; x.enabled = false; return x; }()); r.step(0);
    r.configure(on); r.step(100);
    CHECK(f.take().empty(), "nothing left over from before it was switched off");
}

// through the receiver: a recording is never reported, a radio is
static void testReceiver(FakeServer& f) {
    catsreport::setStation(station());
    catsreport::configure(config(f));
    const double fs = 768000;
    const auto play = [&](bool live, const char* call) {
        Opt o; o.call = call; o.unixTime = (uint64_t)systemNowSec();
        std::vector<std::complex<float>> iq((size_t)(fs * 0.2)), x = cats::modulate(cats::encodeFrame(whiskers(o)), fs);
        iq.insert(iq.end(), x.begin(), x.end()); iq.resize((size_t)(fs * 2.2));
        for (size_t i = 0; i < iq.size(); i++) iq[i] = iq[i] * 0.3f + std::complex<float>((i * 7919 % 101) / 1e5f, (i * 104729 % 97) / 1e5f);
        CatsReceiver rx;
        rx.setLive(live);
        rx.configure(fs);
        for (size_t i = 0; i < iq.size(); i += 4096) rx.feed((const cf32*)iq.data() + i, std::min<size_t>(4096, iq.size() - i));
        CatsTelemetry t;
        CHECK(rx.telemetry(t, 0) && t.blocksOk == 1, "%s decodes once (%llu)", call, (unsigned long long)t.blocksOk);
    };
    play(false, "TAPE");
    play(true, "RADIO");
    std::string body;
    while (body.empty() && !fails) { for (const Req& q : f.take()) if (isTelemetry(q)) body = q.body; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    CHECK(has(body, "\"payload_callsign\":\"RADIO-11\"") && !has(body, "TAPE") && count(body, "payload_callsign") == 1, "only the radio's packet: %s", body.c_str());
    catsreport::configure(catsreport::Config());
}

int main() {
    netInit();
    FakeServer f;
    if (!f.start()) { std::printf("no local server\n"); return 1; }
    testRequests(f);
    testRepeatsAndRate(f);
    testReconnect(f);
    testNeverSent(f);
    testReceiver(f);
    f.stop();
    return testSummary("cats_report");
}
