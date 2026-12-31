// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RFspace NetSDR and the receivers that speak its protocol (SDR-IP, CloudIQ), receive only. Written from the published "NetSDR Interface
// Specification" Rev. 1.05 (docs/netsdr.md). It has not been tried on a real radio.
// Control is TCP (port 50000): a 16-bit little-endian header (13 bits of length with the header itself, 3 bits of type), a 16-bit item code, then
// the parameters. The radio answers every request with the same item, or with a bare two-byte header (NAK) when it does not know it.
// The samples come over UDP: the same header, a 16-bit sequence number (0 only at the start, after 65535 comes 1), then I and Q as signed
// little-endian integers of 16 or 24 bits.
#include "../net/tcp_client.h"
#include "dect2/common/diag.h"
#include "dect2/net/netradio.h"
#include "native_common.h"
#include <deque>

namespace dect2 {
namespace native {

namespace {

constexpr int kConnectMs = 3000, kReconnectMsTcp = 700;   // a reopen holds up stop(): shorter
constexpr int kAnswerMs = 1500, kStallMs = 3000, kKeepAliveMs = 5000, kStopAnswerMs = 250;
constexpr double kClock = 80e6;
constexpr int kMinDiv = 10, kMaxDiv = 625;    // rate = 80 MHz / (4 * div): 2 Msps down to 32 ksps
constexpr int kMinDiv24 = 15;                 // 24-bit samples: up to 1.333 Msps

enum Item : uint16_t {
    kName = 0x0001, kSerial = 0x0002, kInterface = 0x0003, kVersions = 0x0004, kStatus = 0x0005, kOptions = 0x000A,
    kState = 0x0018, kFrequency = 0x0020, kRfGain = 0x0038, kRfFilter = 0x0044, kAdModes = 0x008A, kRate = 0x00B8,
    kPacketSize = 0x00C4, kUdpAddress = 0x00C5,
};

using Bytes = std::vector<unsigned char>;

Bytes message(int type, uint16_t item, const Bytes& param) {
    const size_t n = param.size() + 4;
    Bytes b{(unsigned char)(n & 255), (unsigned char)((n >> 8 & 31) | type << 5), (unsigned char)(item & 255), (unsigned char)(item >> 8)};
    b.insert(b.end(), param.begin(), param.end());
    return b;
}
Bytes setItem(uint16_t item, const Bytes& param) { return message(0, item, param); }
Bytes askItem(uint16_t item, const Bytes& param = {}) { return message(1, item, param); }
Bytes withLe(Bytes b, uint64_t v, int bytes) { for (int i = 0; i < bytes; i++) b.push_back((unsigned char)(v >> (8 * i))); return b; }
uint64_t le(const Bytes& b, size_t at, size_t bytes) { uint64_t v = 0; for (size_t i = 0; i < bytes && at + i < b.size(); i++) v |= (uint64_t)b[at + i] << (8 * i); return v; }

double rateOf(int div) { return kClock / (4.0 * div); }
int divFor(double rate, int minDiv) {   // the slowest rate that is at least `rate`
    if (!(rate > 0)) rate = 1e6;
    return (int)std::min(std::max(std::floor(kClock / 4 / rate * 1.0001), (double)minDiv), (double)kMaxDiv);
}

struct Info {
    std::string name, serial, interfaceVersion, boot, firmware, hardware, fpga;
    int options = -1;   // -1: not said
};
std::string version100(const Bytes& b, size_t at) {
    if (b.size() < at + 2) return "";
    char t[16];
    snprintf(t, sizeof t, "%u.%02u", (unsigned)le(b, at, 2) / 100, (unsigned)le(b, at, 2) % 100);
    return t;
}
std::string text(const Bytes& b, size_t at) {   // null-terminated ASCII from the network
    std::string s;
    for (; at < b.size() && b[at] && s.size() < 64; at++) if (b[at] >= 0x20 && b[at] < 0x7f) s += (char)b[at];
    return s;
}
void absorb(const Bytes& m, Info& i) {
    if (m.size() < 5) return;
    switch (le(m, 2, 2)) {
    case kName: i.name = text(m, 4); break;
    case kSerial: i.serial = text(m, 4); break;
    case kInterface: i.interfaceVersion = version100(m, 4); break;
    case kOptions: i.options = m[4]; break;
    case kVersions:
        if (m[4] == 0) i.boot = version100(m, 5);
        else if (m[4] == 1) i.firmware = version100(m, 5);
        else if (m[4] == 2) i.hardware = version100(m, 5);
        else if (m[4] == 3 && m.size() >= 7) i.fpga = std::to_string(m[5]) + "/" + std::to_string(m[6]);
        break;
    default: break;
    }
}
std::string describe(const Info& i) {
    std::string s = i.name.empty() ? "unnamed receiver" : i.name;
    auto add = [&](const char* what, const std::string& v) { if (!v.empty()) s += std::string(", ") + what + " " + v; };
    add("serial", i.serial); add("firmware", i.firmware); add("boot code", i.boot); add("hardware", i.hardware); add("FPGA", i.fpga); add("interface", i.interfaceVersion);
    if (i.options > 0) {
        static const char* const names[] = {"sound", "reference lock", "down converter", "up converter", "X2 board"};
        for (int k = 0; k < 5; k++) if (i.options >> k & 1) s += std::string(", ") + names[k];
    }
    return s;
}

// The control connection. One thread at a time uses it; answers come in the order of the requests.
class Control {
public:
    ~Control() { close(); }
    bool open(const std::string& ip, int port, int timeoutMs, std::string& err) {
        close();
        s_ = tcpConnect(ip, port, timeoutMs, err);
        if (s_ == kBadSock) return false;
#ifdef _WIN32
        DWORD t = 500;
        setsockopt(s_, SOL_SOCKET, SO_SNDTIMEO, (const char*)&t, sizeof t);
#else
        timeval t{0, 500000};
        setsockopt(s_, SOL_SOCKET, SO_SNDTIMEO, &t, sizeof t);
#endif
        return true;
    }
    void close() {
        if (s_ != kBadSock) { sockShutdown(s_); sockClose(s_); }
        s_ = kBadSock;
        in_.clear(); pending_.clear(); naks_.clear();
    }
    bool isOpen() const { return s_ != kBadSock; }
    sock_t sock() const { return s_; }
    size_t pending() const { return pending_.size(); }
    bool nakked(uint16_t item) const { return std::find(naks_.begin(), naks_.end(), item) != naks_.end(); }
    void forgetNaks() { naks_.clear(); }
    bool send(const Bytes& m) {
        if (!isOpen() || !sockSendAll(s_, m.data(), m.size())) return false;
        pending_.push_back((uint16_t)le(m, 2, 2));
        return true;
    }
    // reads what comes within waitMs and gives every whole message with an item to f; false: the connection is gone or talks nonsense
    template <class F> bool pump(int waitMs, F f) {
        if (!isOpen()) return false;
        if (!sockWaitReadable(s_, waitMs)) return true;
        unsigned char b[2048];
        const long long n = sockRecv(s_, (char*)b, sizeof b);
        if (n <= 0) return false;
        in_.insert(in_.end(), b, b + n);
        size_t at = 0;
        while (in_.size() - at >= 2) {
            const size_t len = in_[at] | (size_t)(in_[at + 1] & 31) << 8;
            const int type = in_[at + 1] >> 5;
            if (len < 2 || len == 3) return false;
            if (in_.size() - at < len) break;
            const Bytes m(in_.begin() + (long)at, in_.begin() + (long)(at + len));
            at += len;
            if (len == 2) {
                if (!pending_.empty()) { naks_.push_back(pending_.front()); pending_.pop_front(); }
                continue;
            }
            const auto code = (uint16_t)le(m, 2, 2);
            if (type == 0) {   // the answer to a request (type 1 is something the radio says by itself)
                const auto it = std::find(pending_.begin(), pending_.end(), code);
                if (it != pending_.end()) pending_.erase(pending_.begin(), it + 1);
            }
            if (type <= 1) f(m);
        }
        in_.erase(in_.begin(), in_.begin() + (long)at);
        return true;
    }
    // waits until everything sent is answered; false: the connection is gone, or go() said to give up
    template <class F, class Go> bool settle(int ms, F f, Go go) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (!pending_.empty() && std::chrono::steady_clock::now() < end) if (!go() || !pump(20, f)) return false;
        return true;
    }

private:
    sock_t s_ = kBadSock;
    Bytes in_;
    std::deque<uint16_t> pending_;    // the items asked for or set and not answered yet
    std::vector<uint16_t> naks_;      // the items the radio refused
};

bool splitAddress(const std::string& a, std::string& host, int& port) {
    const size_t c = a.rfind(':');
    if (c == std::string::npos || c == 0) return false;
    host = a.substr(0, c);
    port = atoi(a.c_str() + c + 1);
    return port > 0 && port < 65536;
}

bool resolveIpv4(const std::string& host, std::string& ip, uint32_t& addr) {   // the protocol carries IPv4 addresses only
    netInit();
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    if (dect2::netgate::resolve(host.c_str(), "50000", &hints, &res) != 0 || !res) return false;
    sockaddr_in a{};
    memcpy(&a, res->ai_addr, sizeof a);
    freeaddrinfo(res);
    char b[INET_ADDRSTRLEN] = "";
    inet_ntop(AF_INET, &a.sin_addr, b, sizeof b);
    ip = b;
    addr = a.sin_addr.s_addr;
    return !ip.empty();
}

// connects and asks the radio who it is: the name must come, the rest may be refused
template <class Go> bool connectAndIdentify(Control& c, const std::string& host, int port, int timeoutMs, Info& info, uint32_t& addr, std::string& err, Go go) {
    const std::string where = host + ":" + std::to_string(port);
    std::string ip, e;
    if (!resolveIpv4(host, ip, addr)) { DIAG_ERROR(562313, "The address %s could not be resolved to an IPv4 address, so the NetSDR is not opened.", host.c_str()); err = "cannot find the address " + host; return false; }
    if (!c.open(ip, port, timeoutMs, e)) { DIAG_ERROR(562317, "Connecting to the NetSDR at %s failed (%s), so it is not opened.", where.c_str(), e.c_str()); err = e; return false; }
    bool ok = c.send(askItem(kName)) && c.send(askItem(kSerial)) && c.send(askItem(kInterface)) && c.send(askItem(kOptions));
    for (int id = 0; id < 4 && ok; id++) ok = c.send(askItem(kVersions, {(unsigned char)id}));
    ok = ok && c.settle(std::min(timeoutMs, kAnswerMs), [&](const Bytes& m) { absorb(m, info); }, go);
    if (!ok || info.name.empty()) {
        DIAG_ERROR(562324, "What answers at %s does not say its name as a NetSDR does, so it is not opened (another device, or another program is connected to the radio).", where.c_str());
        err = where + " answered, but not as a NetSDR (another device on that port, or another program is connected to the radio)";
        return false;
    }
    return true;
}

} // namespace

// returns the bits of a sample, 16 or 24; 0: not a packet of samples
int netSdrParseIq(const unsigned char* b, size_t n, uint16_t& seq, std::vector<cf32>& out) {
    out.clear();
    if (n < 4 || b[1] >> 5 != 4 || (b[0] | (size_t)(b[1] & 31) << 8) != n) return 0;
    const int bits = n == 1444 || n == 388 ? 24 : n == 1028 || n == 516 ? 16 : 0;
    if (!bits) return 0;
    seq = (uint16_t)(b[2] | b[3] << 8);
    const unsigned char* p = b + 4;
    if (bits == 24) {
        out.resize((n - 4) / 6);
        auto v = [](const unsigned char* q) { return (float)((int32_t)((uint32_t)q[0] << 8 | (uint32_t)q[1] << 16 | (uint32_t)q[2] << 24) >> 8) * (1.f / 8388608); };
        for (auto& z : out) { z = cf32(v(p), v(p + 3)); p += 6; }
    } else {
        out.resize((n - 4) / 4);
        auto v = [](const unsigned char* q) { return (float)(int16_t)(q[0] | q[1] << 8) * (1.f / 32768); };
        for (auto& z : out) { z = cf32(v(p), v(p + 2)); p += 4; }
    }
    return bits;
}
// how many packets are missing before `seq` when `expect` was due: the count runs 1 ... 65535, 1. Negative: an old packet
int netSdrGap(uint16_t expect, uint16_t seq) {
    const int d = ((int)seq - (int)expect + 65535) % 65535;
    return d > 32767 ? d - 65535 : d;
}

class NetSdrSource : public NativeSource {
public:
    explicit NetSdrSource(std::string addr) : addr_(std::move(addr)) {}
    ~NetSdrSource() override { stop(); }
    void stop() override { NativeSource::stop(); lostAt_ = {}; }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        std::string host;
        int port = 0;
        if (!splitAddress(addr_, host, port)) { DIAG_ERROR(562331, "The NetSDR address %s is not in host:port form, so no connection is tried.", addr_.c_str()); err = "NetSDR: bad address " + addr_ + " (host:port)"; openFailure_ = OpenFailure::Final; return false; }
        const bool again = lostAt_.time_since_epoch().count() != 0;
        openFailure_ = OpenFailure::Retry;
        info_ = {};
        std::string e;
        if (!connectAndIdentify(ctl_, host, port, again ? kReconnectMsTcp : kConnectMs, info_, radioIp_, e, [this] { return !openCancelled(); })) { err = "NetSDR: " + e; return false; }
        if (!openUdp(port)) {
            DIAG_ERROR(562338, "OnAir SDR could not open a UDP port to receive the samples of the NetSDR at %s, so it is not opened.", addr_.c_str());
            err = "NetSDR: cannot open a UDP port to receive the samples";
            return false;
        }
        fprintf(stderr, "NetSDR: connected to %s: %s\n", addr_.c_str(), describe(info_).c_str());
        fflush(stderr);
        sentHz_ = -1; sentDb_ = 1; sentModes_ = -1;
        if (!configure(s, err, false)) return false;
        if (again) {
            const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - lostAt_).count();
            const auto n = (uint64_t)std::llround(sec * rate_);
            if (ring_) ring_->noteLost(n);
            fprintf(stderr, "NetSDR: reconnected after %.1f s, about %llu samples lost\n", sec, (unsigned long long)n);
            fflush(stderr);
            lostAt_ = {};
        }
        return true;
    }
    // live: only notes what is wanted, the stream thread sends it (it alone uses the connection then)
    bool configure(const TuneSettings& s, std::string& err, bool live) override {
        hz_ = std::max(0.0, ppmCorrectedHz(s.centerHz, radioPpm(s)));
        db_ = -10 * (int)std::lround(std::min(std::max(-s.gainDb, 0.0), 30.0) / 10);
        modes_ = (radioOption(s, "dither", "1") == "1" ? 1 : 0) | (radioOption(s, "adgain", "0") == "1" ? 2 : 0);
        requested_ = s.sampleRate;
        std::string warn;
        if (!live) {
            const std::string bits = radioOption(s, "bits", "auto");
            const int div = divFor(s.sampleRate, kMinDiv);
            bits_ = bits != "16" && div >= kMinDiv24 ? 24 : 16;
            smallPackets_ = radioOption(s, "packets", "large") == "small";
            setupKey_ = setupKey(s);
            ctl_.forgetNaks();
            sockaddr_in me{}, udp{};
            socklen_t ln = sizeof me, lu = sizeof udp;
            if (getsockname(ctl_.sock(), (sockaddr*)&me, &ln) != 0 || getsockname(udp_, (sockaddr*)&udp, &lu) != 0) { err = "NetSDR: the connection to " + addr_ + " dropped"; return false; }
            double told = 0;
            bool ok = ctl_.send(setItem(kUdpAddress, withLe(withLe({}, ntohl(me.sin_addr.s_addr), 4), ntohs(udp.sin_port), 2)));
            ok = ok && ctl_.send(setItem(kRfFilter, {0, 0}));   // channel 1, automatic
            ok = ok && ctl_.send(setItem(kPacketSize, {(unsigned char)(smallPackets_ ? 1 : 0)}));
            ok = ok && ctl_.send(setItem(kRate, withLe({0}, (uint64_t)rateOf(div), 4)));
            ok = ok && sendWanted();
            ok = ok && ctl_.settle(kAnswerMs, [&](const Bytes& m) { if (le(m, 2, 2) == kRate && m.size() >= 9) told = (double)le(m, 5, 4); }, [this] { return !openCancelled(); });
            if (!ok) { DIAG_ERROR(562345, "The NetSDR at %s closed the connection while it was being set up.", addr_.c_str()); err = "NetSDR: the connection to " + addr_ + " dropped"; return false; }
            if (ctl_.nakked(kRate) || ctl_.nakked(kFrequency)) {
                DIAG_ERROR(562352, "The NetSDR at %s refused the sample rate or the frequency, so it is not used.", addr_.c_str());
                err = "NetSDR: the receiver refused the " + std::string(ctl_.nakked(kRate) ? "sample rate" : "frequency");
                return false;
            }
            if (ctl_.nakked(kUdpAddress) && !udpDefaultPort_) {
                DIAG_ERROR(562359, "The NetSDR at %s cannot send to another UDP port and its usual one is taken on this computer.", addr_.c_str());
                err = "NetSDR: the UDP port the receiver sends to is used by another program on this computer";
                return false;
            }
            rate_ = rateOf(div);
            // the receiver says what it really runs at; a number outside what it can do is not believed
            if (told >= rateOf(kMaxDiv) - 2 && told <= rateOf(kMinDiv) + 2 && std::fabs(told - rate_) > 1.5) rate_ = told;
            if (ctl_.nakked(kRfGain)) addNote(warn, "the receiver refused the RF gain setting");
            if (ctl_.nakked(kAdModes)) addNote(warn, "the receiver refused the A/D settings");
            if (bits == "24" && bits_ == 16) addNote(warn, "24-bit samples go up to 1.333 Msps: 16-bit samples are used at this rate");
        }
        if (!(info_.options > 0 && info_.options & 4) && (s.centerHz < 10e3 || s.centerHz > 32e6)) addNote(warn, freqSpecNote("NetSDR", s.centerHz, 10e3, 32e6));
        if (!warn.empty()) err = warn;
        else checkRate(s.sampleRate, err);
        return true;
    }
    bool needsRestart(const TuneSettings& s) const override { return setupKey(s) != setupKey_; }
    bool overNetwork() const override { return true; }
    void closeDevice() override {
        ctl_.close();
        if (udp_ != kBadSock) sockClose(udp_);
        udp_ = kBadSock;
    }
    void streamLoop() override {
        using clock = std::chrono::steady_clock;
        const auto ignore = [](const Bytes&) {};
        std::vector<cf32> iq;
        unsigned char b[2048];
        while (recvfrom(udp_, (char*)b, sizeof b, 0, nullptr, nullptr) > 0 && run_) {}   // left over from before
        const Bytes run = {0x80, 2, (unsigned char)(bits_ == 24 ? 0x80 : 0), 0};   // complex samples, run, their size, until stopped
        ctl_.forgetNaks();
        bool alive = ctl_.send(setItem(kState, run));
        auto lastData = clock::now(), lastSent = lastData, lastCtl = lastData;
        bool haveSeq = false;
        uint16_t expect = 0;
        int old = 0;
        const char* why = alive ? nullptr : "the control connection dropped";
        while (run_ && !why) {
            const auto now = clock::now();
            if (now - lastCtl > std::chrono::milliseconds(10)) {
                lastCtl = now;
                const bool refused = ctl_.nakked(kFrequency);
                if (!ctl_.pump(0, ignore)) { why = "the control connection dropped"; break; }
                if (ctl_.nakked(kState)) { why = "it refused to start"; break; }
                if (!refused && ctl_.nakked(kFrequency)) DIAG_EVERY(562366, 5, "The NetSDR at %s refused a frequency and stays on the one before.", addr_.c_str());
                if (ctl_.pending() < 4 && !sendWanted()) { why = "the control connection dropped"; break; }
                if (now - lastSent > std::chrono::milliseconds(kKeepAliveMs)) {   // a request that changes nothing keeps the connection in use
                    lastSent = now;
                    if (ctl_.pending() < 16 && !ctl_.send(askItem(kStatus))) { why = "the control connection dropped"; break; }
                }
            }
            if (now - lastData > std::chrono::milliseconds(kStallMs)) { why = "no samples for 3 seconds (a firewall that blocks UDP, or the network)"; break; }
            if (!sockWaitReadable(udp_, 10)) continue;
            for (int k = 0; k < 256 && run_; k++) {
                sockaddr_in from{};
                socklen_t fl = sizeof from;
                const long long n = recvfrom(udp_, (char*)b, sizeof b, 0, (sockaddr*)&from, &fl);
                if (n <= 0) break;
                uint16_t seq = 0;
                if (from.sin_addr.s_addr != radioIp_ || netSdrParseIq(b, (size_t)n, seq, iq) != bits_) continue;
                lastData = now;
                if (haveSeq && seq != 0) {
                    const int gap = netSdrGap(expect, seq);
                    if (gap < 0 && ++old < 16) continue;   // late: its place was filled already
                    if (gap > 0) fillGap(gap, iq.size());
                }
                old = 0;
                haveSeq = true;
                expect = seq == 65535 ? 1 : (uint16_t)(seq + 1);
                push(iq.data(), iq.size());
            }
        }
        // stop, and wait for the answer: closing at once could overtake the message
        if (ctl_.send(setItem(kState, {0x80, 1, run[2], 0}))) ctl_.settle(kStopAnswerMs, ignore, [] { return true; });
        if (run_) {
            DIAG(562373, "The stream of the NetSDR at %s ended (%s), so it is opened again.", addr_.c_str(), why ? why : "unknown");
            lostAt_ = clock::now();
        }
    }

private:
    static std::string setupKey(const TuneSettings& s) { return radioOption(s, "bits", "auto") + "/" + radioOption(s, "packets", "large"); }
    // the radio sends to its own port number on this computer unless told otherwise: that port if it is free, else any
    bool openUdp(int port) {
        for (const int p : {port, 0}) {
            udp_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (udp_ == kBadSock) return false;
            for (int size : {4 << 20, 1 << 20}) if (setsockopt(udp_, SOL_SOCKET, SO_RCVBUF, (const char*)&size, sizeof size) == 0) break;
            sockaddr_in a{};
            a.sin_family = AF_INET;
            a.sin_port = htons((uint16_t)p);
            a.sin_addr.s_addr = htonl(INADDR_ANY);
            if (dect2::netgate::bind(udp_, (const sockaddr*)&a, sizeof a) == 0) { sockSetNonBlocking(udp_, true); udpDefaultPort_ = p != 0; return true; }
            sockClose(udp_);
            udp_ = kBadSock;
        }
        return false;
    }
    bool sendWanted() {
        const auto hz = (long long)std::llround(hz_.load());
        const int db = db_, modes = modes_;
        bool ok = true;
        if (hz != sentHz_) { ok = ctl_.send(setItem(kFrequency, withLe({0}, (uint64_t)hz, 5))); sentHz_ = hz; }
        if (ok && db != sentDb_) { ok = ctl_.send(setItem(kRfGain, {0, (unsigned char)(int8_t)db})); sentDb_ = db; }
        if (ok && modes != sentModes_) { ok = ctl_.send(setItem(kAdModes, {0, (unsigned char)modes})); sentModes_ = modes; }
        return ok;
    }
    void fillGap(int packets, size_t each) {
        const uint64_t lost = (uint64_t)packets * each;
        lostPackets_ += (uint64_t)packets;
        if (ring_) ring_->noteLost(lost);
        DIAG_EVERY(562387, 5, "%d packets of samples of the NetSDR were lost on the network (%llu so far): the gap is filled with silence.", packets, (unsigned long long)lostPackets_);
        zeros_.assign(each, cf32(0.f, 0.f));
        for (uint64_t left = std::min(lost, (uint64_t)rate_); left > 0 && run_;) {   // a second of silence at most
            const size_t n = (size_t)std::min<uint64_t>(left, each);
            push(zeros_.data(), n);
            left -= n;
        }
    }

    std::string addr_;
    Control ctl_;
    sock_t udp_ = kBadSock;
    bool udpDefaultPort_ = false, smallPackets_ = false;
    uint32_t radioIp_ = 0;
    Info info_;
    int bits_ = 24;
    std::string setupKey_;
    std::atomic<double> hz_{0};
    std::atomic<int> db_{0}, modes_{0};
    long long sentHz_ = -1;
    int sentDb_ = 1, sentModes_ = -1;
    uint64_t lostPackets_ = 0;
    std::vector<cf32> zeros_;
    std::chrono::steady_clock::time_point lostAt_{};
};

bool netSdrProbe(const std::string& host, int port, int timeoutMs, std::string& err) {
    Control c;
    Info i;
    uint32_t addr = 0;
    return connectAndIdentify(c, host, port, timeoutMs, i, addr, err, [] { return true; });
}

DeviceInfo netSdrDevice(const std::string& host, int port) {
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "netsdr";
    d.nativeArgs = host + ":" + std::to_string(port);
    d.serial = d.nativeArgs;
    d.name = "RFspace NetSDR " + (port == 50000 ? host : d.nativeArgs) + " (network)";
    // a short list of the rates it can do, for the rate menu (32 ksps ... 2 Msps)
    for (int k : {625, 500, 400, 250, 200, 125, 100, 80, 50, 40, 25, 20, 16, 15, 10}) d.rateRanges.push_back({rateOf(k), rateOf(k)});
    d.minRateHz = rateOf(kMaxDiv);
    d.maxRateHz = rateOf(kMinDiv);
    d.minFreqHz = 10e3;
    d.maxFreqHz = 32e6;
    d.gainMinDb = -30;
    d.gainMaxDb = 0;
    d.gainNote = "The gain control is the receiver's RF attenuator, in steps of 10 dB: 0 dB is full sensitivity, -30 dB the most attenuation.";
    d.settings = {ppmSetting(0.1),
        choiceSetting("bits", "Sample size", "Auto: 24-bit samples up to 1.333 Msps, 16-bit samples above. 16 bit needs less of the network.", {"auto", "24", "16"}, {"Auto", "24 bit", "16 bit"}, "auto"),
        choiceSetting("packets", "Packet size", "Small packets can help when the receiver is reached over the internet.", {"large", "small"}, {"Large", "Small"}, "large"),
        choiceSetting("dither", "A/D dither", "Adds a little noise at the converter, which lowers false signals when the band is quiet.", {"1", "0"}, {"On", "Off"}, "1"),
        choiceSetting("adgain", "A/D gain", "1.5 gives the converter a little more signal; it overloads sooner.", {"0", "1"}, {"1.0", "1.5"}, "0")};
    return d;
}

std::unique_ptr<IqSource> makeNetSdr(const DeviceInfo& d) { return std::make_unique<NetSdrSource>(d.nativeArgs); }

} // namespace native
} // namespace dect2
