// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/net/cats_report.h"
#include "dect2/common/str.h"
#include "dect2/common/thread_name.h"
#include "dect2/common/timecompat.h"
#include "dect2/net/felinet.h"
#include "dect2/tv/iptv.h"
#include "tcp_client.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <thread>

namespace dect2 {
namespace catsreport {

namespace {
constexpr size_t kQueueMax = 500, kBatchMax = 100;
std::string num(double v, int dec) { char b[48]; std::snprintf(b, sizeof b, "%.*f", dec, v); return b; }
bool taken(int code) { return code >= 200 && code <= 299; }
}  // namespace

std::string reportJson(const Config& c, const SondeHubStation& st, const cats::Packet& p, double wallUtc, std::string* why) {
    auto no = [&](const char* r) { if (why) *why = r; return std::string(); };
    if (!sondehub::validUploader(c.call)) return no("needs your callsign");
    const std::string pos = sondehub::positionJson(SondeHubConfig(), st);
    if (pos == "null") return no("needs your station position");
    if (!p.dataFecOk) return no("checksum wrong");
    if (!felinet::heardOnAirOnly(p.raw)) return no("came over the Internet");
    if (p.icon != kBalloonIcon) return no("not a balloon (its icon)");
    const std::string call = str::upper(p.callsign);
    if (!p.hasId || call.size() < 3 || call.size() > 32 || call == "N0CALL" || call == "NOCALL") return no("no callsign");
    for (unsigned char ch : call) if (ch <= 0x20 || ch >= 0x7f) return no("no callsign");
    if (!p.hasGps || (p.lat == 0 && p.lon == 0) || !(std::fabs(p.lat) <= 90) || !(std::fabs(p.lon) <= 180)) return no("no position");
    if (!(p.altM > -500 && p.altM < 60000)) return no("altitude out of range");
    if (p.hasTime && std::fabs((double)p.unixTime - wallUtc) > 3600) return no("its time is more than an hour from the clock");
    std::string o = "{\"software_name\":\"" + std::string(sondehub::kSoftwareName) + "\"";
    o += ",\"software_version\":\"" + sondehub::jsonEscape(sondehub::softwareVersion()) + "\"";
    o += ",\"uploader_callsign\":\"" + sondehub::jsonEscape(str::trimChars(c.call, " \t")) + "\"";
    o += ",\"time_received\":\"" + sondehub::isoTime(wallUtc) + "\"";
    o += ",\"payload_callsign\":\"" + sondehub::jsonEscape(p.callsign) + (p.ssid ? "-" + std::to_string(p.ssid) : "") + "\"";
    o += ",\"datetime\":\"" + sondehub::isoTime(p.hasTime ? (double)p.unixTime : wallUtc) + "\"";   // the time is optional in a CATS packet
    o += ",\"lat\":" + num(p.lat, 6) + ",\"lon\":" + num(p.lon, 6) + ",\"alt\":" + num(p.altM, 1);
    if (std::isfinite(p.speedMps) && p.speedMps >= 0) o += ",\"vel_h\":" + num(p.speedMps, 2) + ",\"heading\":" + num(p.headingDeg, 1);
    o += ",\"modulation\":\"CATS\",\"baud_rate\":9600,\"uploader_position\":" + pos + "}";
    return o;
}

uint64_t packetHash(const std::vector<uint8_t>& w) {
    uint64_t h = 1469598103934665603ull;   // FNV-1a
    for (size_t i = 0; i + 2 <= w.size();) {
        const size_t e = std::min(w.size(), i + 2 + w[i + 1]);
        if (w[i] != 4) for (size_t k = i; k < e; k++) h = (h ^ w[k]) * 1099511628211ull;
        i = e;
    }
    return h;
}

void Reporter::configure(const Config& in) {
    Config c = in;
    if (!sondehub::allowed()) c.enabled = false;
    std::lock_guard<std::mutex> lk(mu_);
    if (c.enabled == cfg_.enabled && c.call == cfg_.call && c.server == cfg_.server) return;
    cfg_ = c;
    gen_++;
    q_.clear(); batch_.clear(); seen_.clear(); tries_ = 0;   // nextT_ stays: switching off and on is no way around the upload interval
    listenerT_ = -1e18;
    stat_ = Status();
}

void Reporter::setStation(const SondeHubStation& st) { std::lock_guard<std::mutex> lk(mu_); st_ = st; }

void Reporter::submit(const cats::Packet& p, double wallUtc, double t) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!cfg_.enabled) return;
    std::string why;
    std::string js = reportJson(cfg_, st_, p, wallUtc, &why);
    if (js.empty()) { stat_.skipped++; stat_.skipWhy = why; return; }
    for (auto it = seen_.begin(); it != seen_.end();) { if (t - it->second >= kDuplicateS) it = seen_.erase(it); else ++it; }
    if (!seen_.emplace(packetHash(p.raw), t).second) { stat_.duplicates++; return; }
    if (q_.size() >= kQueueMax) { q_.pop_front(); stat_.dropped++; }
    q_.push_back(std::move(js));
}

// the answer code, 0: none. text: the answer or the error in words
int Reporter::put(const Config& c, const char* path, const std::string& body, std::string& text) {
    iptv::HttpOptions o;
    o.userAgent = sondehub::userAgent();
    o.method = "PUT";
    o.requestBody = body;
    o.keepErrorBody = true;
    o.connectTimeoutMs = 20000; o.readTimeoutMs = 20000; o.maxRedirects = 0;
    o.headers.push_back({"Content-Type", "application/json"});
    std::string base = c.server, ans;
    while (!base.empty() && base.back() == '/') base.pop_back();
    iptv::HttpResult r;
    if (!iptv::httpRequestAll(base + path, o, ans, r) || r.status == 0) { text = r.error.empty() ? "no answer" : r.error; return 0; }
    text = "HTTP " + std::to_string(r.status) + (ans.empty() ? "" : ": " + sondehub::answerText(ans));
    if (taken(r.status)) text = ans;   // the caller looks for refused reports in it
    return r.status;
}

void Reporter::failed(double t, const std::string& why) {
    stat_.connected = false;
    stat_.lastError = why;
    if (++tries_ >= kTries) { stat_.dropped += batch_.size(); batch_.clear(); }
    nextT_ = t + kUploadEveryS * (1 << std::min(tries_, 4));
    if (batch_.empty()) tries_ = 0;
}

void Reporter::step(double t) {
    Config c; SondeHubStation st; uint64_t gen; bool listener;
    std::vector<std::string> objs;
    std::string lj;
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enabled || t < nextT_ || (batch_.empty() && q_.empty())) return;
        while (batch_.size() < kBatchMax && !q_.empty() && tries_ == 0) { batch_.push_back(std::move(q_.front())); q_.pop_front(); }
        c = cfg_; st = st_; gen = gen_; objs = batch_;
        nextT_ = t + kUploadEveryS;
        SondeHubConfig h; h.call = c.call;
        lj = sondehub::listenerJson(h, st);
        listener = st.set && (t - listenerT_ >= kListenerEveryS || (lj != lastListener_ && t - listenerT_ >= 60));
    }
    std::string text;
    if (listener) {
        const int code = put(c, "/amateur/listeners", lj, text);
        std::lock_guard<std::mutex> lk(mu_);
        if (gen != gen_) return;
        if (code == 0 || code >= 500) { failed(t, text); return; }
        listenerT_ = t; lastListener_ = lj;
    }
    const std::string body = sondehub::jsonArray(objs);
    const int code = put(c, "/amateur/telemetry", body, text);
    std::lock_guard<std::mutex> lk(mu_);
    if (gen != gen_) return;
    lastJson_ = body;
    if (code == 0 || code >= 500) { failed(t, text); return; }
    batch_.clear(); tries_ = 0;
    stat_.connected = taken(code);
    if (taken(code)) {
        const sondehub::Reply r = sondehub::analyseReply(text);
        const size_t bad = std::min((size_t)r.rejected, objs.size());
        stat_.sent += objs.size() - bad; stat_.dropped += bad;
        stat_.lastError = bad ? r.text : std::string();
    } else { stat_.dropped += objs.size(); stat_.lastError = text; }
}

Status Reporter::status() const { std::lock_guard<std::mutex> lk(mu_); return stat_; }
std::string Reporter::lastJson() const { std::lock_guard<std::mutex> lk(mu_); return lastJson_; }

// ---------------------------------------------------------------- the program's reporter
namespace {
struct Worker {
    Reporter rep;
    std::mutex mu;
    std::condition_variable cv;
    bool on = false;
    std::thread th;
    void run() {
        for (;;) {
            {
                std::unique_lock<std::mutex> lk(mu);
                cv.wait(lk, [&] { return on; });
                cv.wait_for(lk, std::chrono::milliseconds(500));
            }
            rep.step(steadyNowSec());
        }
    }
};
Worker& W() { static Worker* w = new Worker; return *w; }   // never destroyed: the receiver may still report at exit
}  // namespace

bool available() { return !kBrowserNoNet && iptv::httpsAvailable(); }

void configure(const Config& in) {
    Worker& w = W();
    Config c = in;
    c.enabled = c.enabled && available() && sondehub::allowed();
    w.rep.configure(c);
    {
        std::lock_guard<std::mutex> lk(w.mu);
        if (w.on == c.enabled) return;
        w.on = c.enabled;
        if (w.on && !w.th.joinable()) { netInit(); w.th = namedThread("onair-catsreport", [&w] { w.run(); }); }
    }
    w.cv.notify_one();
}
void setStation(const SondeHubStation& st) { W().rep.setStation(st); }
void submit(const cats::Packet& p) { W().rep.submit(p, systemNowSec(), steadyNowSec()); }
Status status() { return W().rep.status(); }

}  // namespace catsreport
}  // namespace dect2
