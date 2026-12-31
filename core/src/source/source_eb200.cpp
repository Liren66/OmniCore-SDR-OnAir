// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Rohde & Schwarz PR100 / EB200 / EB500 / EM100 / DDF255 over the network: SCPI on TCP (port 5555), the IF (IQ) stream on UDP or TCP.
// Protocol facts and assumptions: eb200_proto.h. Never tried on a real device.
#include "../net/tcp_client.h"
#include "eb200_proto.h"
#include "dect2/common/diag.h"
#include "dect2/net/net_proto.h"
#include "native_common.h"
#include "dect2/net/netradio.h"
#include <mutex>
#include "dect2/common/platform.h"

namespace dect2 {
namespace native {

namespace {

constexpr int kConnectMs = 8000;   // as the other network radios
constexpr int kReplyMs = 5000;
constexpr int kStallMs = 3000;
constexpr int kTcpDataOffset = 10;   // TCP data port = command port + 10
constexpr unsigned kMaxGapPackets = 2000;   // a longer hole is not filled: it is a restart of the counter or a long outage
constexpr double kRatePerHz = 1.28;   // PR100: 640 kS/s at 500 kHz. Used to pick a bandwidth, and when the stream gives no rate (assumed)

// IF bandwidths (kHz) of the data sheets; the PR100 ends at 500, what is above belongs to larger receivers (assumed). The device's own
// "BAND? MAX" cuts the list, and "BAND?" says what it took.
const double kBandsKhz[] = {0.15, 0.3, 0.6, 1, 1.5, 2.1, 2.4, 2.7, 3.1, 4, 4.8, 6, 9, 12, 15, 30, 50, 120, 150, 250, 300, 500,
                            800, 1000, 1250, 1500, 2000, 5000, 8000, 10000};

double pickBandwidth(const TuneSettings& s, double maxHz) {
    const std::string o = radioOption(s, "bandwidth", "auto");
    if (o != "auto" && atof(o.c_str()) > 0) return std::min(atof(o.c_str()) * 1e3, maxHz);
    for (double k : kBandsKhz) {
        if (k * 1e3 >= maxHz) break;
        if (k * 1e3 * kRatePerHz >= s.sampleRate * 0.999) return k * 1e3;
    }
    return maxHz;
}

std::string localIp(sock_t s) {
    sockaddr_storage a{};
    socklen_t n = sizeof a;
    char host[128] = {0};
    if (getsockname(s, (sockaddr*)&a, &n) != 0 || getnameinfo((sockaddr*)&a, n, host, sizeof host, nullptr, 0, NI_NUMERICHOST) != 0) return {};
    return host;
}
int localPort(sock_t s) {
    sockaddr_storage a{};
    socklen_t n = sizeof a;
    if (getsockname(s, (sockaddr*)&a, &n) != 0) return 0;
    return ntohs(a.ss_family == AF_INET6 ? ((sockaddr_in6*)&a)->sin6_port : ((sockaddr_in*)&a)->sin_port);
}
// a UDP socket on the address the command connection leaves from, any free port
sock_t udpBeside(sock_t ctl) {
    sockaddr_storage a{};
    socklen_t n = sizeof a;
    if (getsockname(ctl, (sockaddr*)&a, &n) != 0) return kBadSock;
    if (a.ss_family == AF_INET6) ((sockaddr_in6*)&a)->sin6_port = 0; else ((sockaddr_in*)&a)->sin_port = 0;
    sock_t u = socket(a.ss_family, SOCK_DGRAM, IPPROTO_UDP);
    if (u == kBadSock) return u;
    const int want = 4 << 20;
    setsockopt(u, SOL_SOCKET, SO_RCVBUF, (const char*)&want, sizeof want);
    if (netgate::bind(u, (sockaddr*)&a, n) != 0) { sockClose(u); return kBadSock; }
    return u;
}

} // namespace

class Eb200Source : public NativeSource {
public:
    explicit Eb200Source(std::string addr) : addr_(std::move(addr)) {}
    ~Eb200Source() override { stop(); }
    std::string statusNote() const override {
        const uint64_t n = lostPackets_;
        return n ? "R&S receiver: " + std::to_string(n) + " packets lost (filled with silence)" : std::string();
    }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        std::string host;
        int port = 0;
        if (!netp::splitHostPort(addr_, host, port)) { err = "R&S receiver: bad address " + addr_ + " (host:port)"; openFailure_ = OpenFailure::Final; return false; }
        std::string e;
        const sock_t c = tcpConnect(host, port, kConnectMs, e);
        if (c == kBadSock) { DIAG_ERROR(918342, "Connecting to the R&S receiver at %s failed (%s), so the source stays closed.", addr_.c_str(), e.c_str()); err = "R&S receiver: " + e; return false; }
        { std::lock_guard<std::mutex> lk(sendMu_); ctl_ = c; }
        if (openCancelled()) { err = "R&S receiver: stopped"; return false; }
        sockRecvTimeout(ctl_, kReplyMs);
        std::string id;
        if (!ask("*IDN?\n", id)) { err = "R&S receiver: " + addr_ + " does not answer SCPI commands"; return false; }
        fprintf(stderr, "eb200: connected to %s (%s)\n", addr_.c_str(), id.c_str());
        udp_ = radioOption(s, "transport", "udp") != "tcp";
        sock_t d = kBadSock;
        if (udp_) d = udpBeside(ctl_);
        else d = tcpConnect(host, port + kTcpDataOffset, kConnectMs, e);
        if (d == kBadSock) { err = udp_ ? "R&S receiver: cannot open a UDP port for the data" : "R&S receiver (data port): " + e; return false; }
        { std::lock_guard<std::mutex> lk(sendMu_); data_ = d; }
        myIp_ = localIp(data_);
        myPort_ = localPort(data_);
        peerIp_ = peerOf(ctl_);
        if (!send("FREQ:MODE CW\n" + eb200::cmdTraceOn(udp_, myIp_, myPort_))) { err = dropped(); return false; }
        std::string v;
        maxBw_ = ask("BAND? MAX\n", v) && atof(v.c_str()) > 0 ? atof(v.c_str()) : 500e3;
        sent_.clear();
        have_ = false;
        buf_.clear();
        return configure(s, err, false);
    }

    bool configure(const TuneSettings& s, std::string& err, bool live) override {
        if (ctl_ == kBadSock) return false;
        bool ok = true;
        const int bits = radioOption(s, "bits", "16") == "32" ? 32 : 16;
        // one command group each, sent only when it changed
        const auto set = [&](const char* key, const std::string& cmd) {
            std::string& was = sent_[key];
            if (ok && was != cmd) { ok = send(cmd); was = cmd; }
        };
        set("freq", eb200::cmdFreq(std::max(s.centerHz, 0.0)));
        set("att", eb200::cmdAttenuator(radioOption(s, "att", "auto")));
        set("gain", eb200::cmdGain(radioOption(s, "gainmode", "manual") == "agc", s.gainDb));
        set("mode", eb200::cmdIfMode(bits));
        if (!live) {   // the stream thread is not running here: replies and data can be read
            requested_ = s.sampleRate;
            bw_ = pickBandwidth(s, maxBw_);
            set("bw", eb200::cmdBandwidth(bw_));
            std::string v;
            if (ok && ask("BAND?\n", v) && atof(v.c_str()) > 0) bw_ = atof(v.c_str());
            if (ok) {
                const double r = learnRate();
                if (r <= 0) { err = "R&S receiver: no IF data arrives from " + addr_ + (udp_ ? " (a firewall may block UDP: try TCP)" : ""); return false; }
                rate_ = r;
                checkRate(s.sampleRate, err);
            }
        }
        if (!ok) err = dropped();
        return ok;
    }
    bool needsRestart(const TuneSettings& s) const override {
        const auto it = sent_.find("bw");
        return it != sent_.end() && it->second != eb200::cmdBandwidth(pickBandwidth(s, maxBw_));
    }

    void closeDevice() override {
        std::lock_guard<std::mutex> lk(sendMu_);
        if (ctl_ != kBadSock) {
            if (data_ != kBadSock) {
                const std::string c = eb200::cmdTraceDelete(udp_, myIp_, myPort_) + eb200::cmdIfMode(0);
                sockSendAll(ctl_, c.data(), c.size());
            }
            sockShutdown(ctl_);
            sockClose(ctl_);
        }
        if (data_ != kBadSock) sockClose(data_);
        ctl_ = data_ = kBadSock;
    }
    bool overNetwork() const override { return true; }

    void streamLoop() override {
        setThreadPriority(ThreadPriority::Realtime);
        auto last = std::chrono::steady_clock::now();
        while (run_) {
            if (sockWaitReadable(ctl_, 0)) {   // nothing is asked while streaming: only the end of the connection
                char junk[256];
                if (sockRecv(ctl_, junk, sizeof junk) <= 0) break;
            }
            const int got = pump(100, [this](const eb200::IfPacket& pk) { take(pk); });
            if (got < 0) break;
            const auto now = std::chrono::steady_clock::now();
            if (got > 0) last = now;
            else if (now - last > std::chrono::milliseconds(kStallMs)) break;
        }
        if (run_) { fprintf(stderr, "eb200: lost the connection to %s\n", addr_.c_str()); fflush(stderr); }
    }
    // stop() while a reconnect waits for the device: the wait returns at once. A restart for a new bandwidth keeps the sockets
    // (streamLoop looks at run_ every 100 ms by itself).
    void abortOpen() override {
        std::lock_guard<std::mutex> lk(sendMu_);
        if (!openCancelled()) return;
        if (ctl_ != kBadSock) sockShutdown(ctl_);
        if (data_ != kBadSock && !udp_) sockShutdown(data_);
    }

private:
    static std::string peerOf(sock_t s) {
        sockaddr_storage a{};
        socklen_t n = sizeof a;
        char host[128] = {0};
        if (getpeername(s, (sockaddr*)&a, &n) != 0 || getnameinfo((sockaddr*)&a, n, host, sizeof host, nullptr, 0, NI_NUMERICHOST) != 0) return {};
        return host;
    }
    std::string dropped() const { return "R&S receiver: the connection to " + addr_ + " dropped"; }
    bool send(const std::string& c) {
        std::lock_guard<std::mutex> lk(sendMu_);
        return ctl_ != kBadSock && sockSendAll(ctl_, c.data(), c.size());
    }
    bool ask(const std::string& q, std::string& reply) {
        if (!send(q)) return false;
        reply.clear();
        char c = 0;
        while (reply.size() < 512) {
            if (sockRecv(ctl_, &c, 1) != 1) return false;
            if (c == '\n') return true;
            if (c != '\r') reply += c;
        }
        return false;
    }
    // Waits up to ms for data and hands every sound IF packet to f. Returns how many, or -1: the data connection is gone.
    template <class F> int pump(int ms, F f) {
        if (!sockWaitReadable(data_, ms)) return 0;
        int got = 0;
        eb200::IfPacket pk;
        pkt_.resize(1 << 17);
        if (udp_) {
            sockaddr_storage from{};
            socklen_t n = sizeof from;
            const long long k = recvfrom(data_, (char*)pkt_.data(), (int)pkt_.size(), 0, (sockaddr*)&from, &n);
            char host[128] = {0};
            if (k <= 0 || getnameinfo((sockaddr*)&from, n, host, sizeof host, nullptr, 0, NI_NUMERICHOST) != 0 || peerIp_ != host) return 0;   // nobody else's datagrams
            if (eb200::parseIf(pkt_.data(), (size_t)k, pk) == eb200::Parse::Ok) { f(pk); got++; }
            return got;
        }
        const long long k = sockRecv(data_, pkt_.data(), pkt_.size());
        if (k <= 0) return -1;
        buf_.insert(buf_.end(), pkt_.begin(), pkt_.begin() + k);
        size_t at = 0;
        while (at < buf_.size()) {
            const long len = eb200::framedSize(buf_.data() + at, buf_.size() - at);
            if (len == 0) break;
            if (len < 0) { at++; continue; }   // look for the next packet start
            if (eb200::parseIf(buf_.data() + at, (size_t)len, pk) == eb200::Parse::Ok) { f(pk); got++; at += (size_t)len; }
            else at++;   // a cut packet may have swallowed the start of the next one
        }
        buf_.erase(buf_.begin(), buf_.begin() + (ptrdiff_t)at);
        return got;
    }
    // The stream's own sample rate at the bandwidth just set: the optional header of the first packet that carries it. 0: no data came.
    double learnRate() {
        const auto t0 = std::chrono::steady_clock::now();
        double rate = 0, any = 0;
        bool seen = false;
        std::chrono::steady_clock::time_point first;
        while (rate <= 0 && !openCancelled() && std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(kStallMs)) {
            if (pump(100, [&](const eb200::IfPacket& pk) {
                    if (!seen) first = std::chrono::steady_clock::now();
                    seen = true;
                    if (pk.sampleRate > 0) any = pk.sampleRate;
                    if (pk.sampleRate > 0 && (pk.bandwidthHz <= 0 || std::fabs(pk.bandwidthHz - bw_) < 1)) rate = pk.sampleRate;
                }) < 0) break;
            // packets without the rate field: it will not appear, so the whole stall time is not waited out
            if (seen && any <= 0 && std::chrono::steady_clock::now() - first > std::chrono::milliseconds(500)) break;
        }
        have_ = false;   // what was read here is not part of the stream
        const auto sane = [](double r) { return r >= 50 && r <= 200e6; };   // the field comes from the network
        return sane(rate) ? rate : sane(any) ? any : seen ? bw_ * kRatePerHz : 0;
    }
    void take(const eb200::IfPacket& pk) {
        if (have_) {
            const uint16_t gap = (uint16_t)(pk.seq - next_);
            if (gap >= 0x8000) return;   // late or doubled: its place is already filled
            if (gap) {
                lostPackets_ += gap;
                if (gap <= kMaxGapPackets) {
                    conv_.assign(pk.pairs, cf32(0.f, 0.f));
                    for (unsigned i = 0; i < gap && run_; i++) push(conv_.data(), conv_.size());
                }
            }
        }
        have_ = true;
        next_ = (uint16_t)(pk.seq + 1);
        conv_.resize(pk.pairs);
        eb200::samples(pk, conv_.data());
        push(conv_.data(), conv_.size());
    }

    std::string addr_, myIp_, peerIp_;
    sock_t ctl_ = kBadSock, data_ = kBadSock;
    std::mutex sendMu_;
    bool udp_ = true, have_ = false;
    int myPort_ = 0;
    uint16_t next_ = 0;
    double bw_ = 0, maxBw_ = 500e3;
    std::map<std::string, std::string> sent_;
    std::vector<uint8_t> pkt_, buf_;
    std::atomic<uint64_t> lostPackets_{0};
};

std::unique_ptr<IqSource> makeEb200(const DeviceInfo& d) { return std::make_unique<Eb200Source>(d.nativeArgs); }

} // namespace native

DeviceInfo eb200Device(const std::string& host, int port) {
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "eb200";
    const bool v6 = host.find(':') != std::string::npos;
    d.nativeArgs = d.serial = (v6 ? "[" + host + "]" : host) + ":" + std::to_string(port);
    d.name = "R&S PR100 / EB200 " + d.serial + " (network)";
    d.network = true;
    d.minRateHz = 0.15e3 * native::kRatePerHz; d.maxRateHz = 500e3 * native::kRatePerHz;   // the PR100; larger receivers go further with the bandwidth setting
    d.gainMinDb = 0; d.gainMaxDb = 140;
    d.gainNote = "Sets the receiver's manual gain control threshold";
    std::vector<std::string> values{"auto"}, names{"Auto"};
    for (double k : native::kBandsKhz) {
        char v[24];
        snprintf(v, sizeof v, "%g", k);
        values.push_back(v);
        names.push_back(std::string(v) + " kHz");
    }
    d.settings = {choiceSetting("bandwidth", "IF bandwidth", "Auto: the narrowest that carries what the mode needs. A PR100 goes up to 500 kHz; larger receivers go further.", values, names, "auto"),
                  choiceSetting("att", "Attenuator", "The receiver's input attenuator.", {"auto", "off", "on"}, {"Auto", "Off", "On"}, "auto"),
                  choiceSetting("gainmode", "Gain control", "Manual: the gain slider. AGC: the receiver's own.", {"manual", "agc"}, {"Manual", "AGC"}, "manual"),
                  choiceSetting("bits", "Sample size", "Bits per I and per Q on the network.", {"16", "32"}, {"16 bit", "32 bit"}, "16"),
                  choiceSetting("transport", "Data connection", "How the IQ data comes: UDP, or TCP (command port + 10) when a firewall or Wi-Fi loses UDP.", {"udp", "tcp"}, {"UDP", "TCP"}, "udp")};
    for (auto& r : d.settings) if (r.key == "transport") r.restart = true;
    return d;
}

} // namespace dect2
