// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The R&S PR100 / EB200 source against a fake receiver on localhost (SCPI server and IF stream over UDP or TCP): the commands, a tone as
// 16 and 32 bit with its frequency and level, lost packets, cut and garbage packets, a closed connection. The fake builds its packets from
// the layout written here, not with the decoder's helpers.
#include "../../core/src/net/tcp_client.h"
#include "../../core/src/source/eb200_proto.h"
#include "dect2/net/netradio.h"
#include "dect2/source/source.h"
#include "dect2/common/mathconst.h"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <memory>
#include <mutex>
#include <random>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#endif

using namespace dect2;
constexpr double kTwoPi = 2 * math::kPi;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static void nap(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

constexpr double kRate = 640000, kTone = 40000, kAmp = 0.5;
constexpr int kPairs = 1024;

static void put(std::vector<uint8_t>& v, uint64_t x, int bytes, bool little) {
    for (int i = 0; i < bytes; i++) v.push_back((uint8_t)(x >> (8 * (little ? i : bytes - 1 - i))));
}

// header 16, attribute 4, trace 8, optional header 44, then I and Q
static std::vector<uint8_t> packet(uint16_t seq, int bits, bool little, double& phase, int pairs = kPairs, uint16_t tag = 901, int opt = 44, double band = 500000) {
    std::vector<uint8_t> v, o;
    const int bytes = pairs * bits / 4;
    put(v, 0x000EB200, 4, false); put(v, 30, 2, false); put(v, 2, 2, false); put(v, seq, 2, false); put(v, 0, 6, false);
    put(v, tag, 2, false); put(v, (uint64_t)(8 + opt + bytes), 2, false);
    put(v, (uint64_t)pairs, 2, false); put(v, 0, 1, false); put(v, opt, 1, false); put(v, 0x80000000u | (little ? 0x20000000u : 0u), 4, false);
    put(o, bits == 16 ? 1 : 2, 2, little); put(o, (uint64_t)(bits / 4), 2, little); put(o, (uint64_t)kRate, 4, little);
    put(o, 100000000, 4, little); put(o, (uint64_t)band, 4, little);
    o.resize((size_t)opt);   // the rest is zero
    v.insert(v.end(), o.begin(), o.end());
    const double full = bits == 16 ? 32768.0 : 2147483648.0;
    for (int i = 0; i < pairs; i++) {
        put(v, (uint64_t)(int64_t)std::lround(kAmp * std::cos(phase) * full), bits / 8, little);
        put(v, (uint64_t)(int64_t)std::lround(kAmp * std::sin(phase) * full), bits / 8, little);
        phase += kTwoPi * kTone / kRate;
    }
    return v;
}

// ------------------------------------------------------------------ the parser alone

static eb200::Parse parseExact(const std::vector<uint8_t>& v, size_t n, eb200::IfPacket& pk) {
    static std::unique_ptr<uint8_t[]> b;   // kept until the next call: pk.data points into it
    b.reset(new uint8_t[n ? n : 1]);   // exactly n bytes: a read past them is seen by the address sanitiser
    if (n) memcpy(b.get(), v.data(), n);
    return eb200::parseIf(b.get(), n, pk);
}

static void testParser() {
    for (int bits : {16, 32}) for (bool little : {false, true}) {
        double ph = 0.3;
        const auto v = packet(7, bits, little, ph, 64);
        eb200::IfPacket pk;
        CHECK(eb200::parseIf(v.data(), v.size(), pk) == eb200::Parse::Ok);
        CHECK(pk.seq == 7 && pk.pairs == 64 && pk.bits == bits && pk.little == little);
        CHECK(pk.sampleRate == kRate && pk.bandwidthHz == 500000 && pk.centerHz == 100e6);
        std::vector<cf32> x(pk.pairs);
        eb200::samples(pk, x.data());
        CHECK(std::abs(x[0] - cf32((float)(kAmp * std::cos(0.3)), (float)(kAmp * std::sin(0.3)))) < 1e-4f);
        for (size_t n = 0; n < v.size(); n++) CHECK(parseExact(v, n, pk) == eb200::Parse::Bad);
        CHECK(eb200::framedSize(v.data(), v.size()) == (long)v.size());
        CHECK(eb200::framedSize(v.data(), 3) == 0 && eb200::framedSize(v.data(), v.size() - 1) == 0);
    }
    for (int opt = 0; opt <= 61; opt++) {   // every optional header length, odd ones too: the fields that fit are read, no more
        double p = 0;
        const auto v = packet(3, 16, false, p, 8, 901, opt);
        eb200::IfPacket pk;
        CHECK(parseExact(v, v.size(), pk) == eb200::Parse::Ok && pk.pairs == 8);
        CHECK(pk.sampleRate == (opt >= 8 ? kRate : 0.0));
        CHECK(pk.bandwidthHz == (opt >= 16 ? 500000.0 : 0.0));
    }
    double ph = 0;
    const auto good = packet(1, 16, false, ph, 16);
    eb200::IfPacket pk;
    const auto broken = [&](size_t at, uint8_t a, uint8_t b) { auto v = good; v[at] = a; v[at + 1] = b; return parseExact(v, v.size(), pk); };
    CHECK(broken(0, 1, 2) == eb200::Parse::Bad);            // magic
    CHECK(broken(18, 0xff, 0xff) == eb200::Parse::Bad);     // attribute length past the end
    CHECK(broken(18, 0, 4) == eb200::Parse::Bad);           // shorter than the trace part
    CHECK(broken(20, 0x7f, 0xff) == eb200::Parse::Bad);     // item count
    CHECK(broken(20, 0, 0) == eb200::Parse::Bad);
    CHECK(broken(22, 0, 0xff) == eb200::Parse::Bad);        // optional header length
    CHECK(broken(16, 0x04, 0xb1) == eb200::Parse::Other);   // another tag
    std::mt19937 r(1);
    for (int k = 0; k < 20000; k++) {
        auto v = good;
        for (int i = 0; i < 4; i++) v[4 + r() % 44] = (uint8_t)r();   // headers, the magic left alone
        const size_t n = r() % (v.size() + 1);
        if (parseExact(v, n, pk) == eb200::Parse::Ok) {
            std::vector<cf32> x(pk.pairs);
            eb200::samples(pk, x.data());
        }
    }
}

static void testCommands() {
    CHECK(eb200::cmdFreq(100.3e6) == "FREQ 100300000\n");
    CHECK(eb200::cmdBandwidth(500e3) == "BAND 500000\n");
    CHECK(eb200::cmdIfMode(16) == "SYST:IF:REM:MODE SHORT\n" && eb200::cmdIfMode(32) == "SYST:IF:REM:MODE LONG\n" && eb200::cmdIfMode(0) == "SYST:IF:REM:MODE OFF\n");
    CHECK(eb200::cmdAttenuator("on") == "INP:ATT:AUTO OFF\nINP:ATT:STAT ON\n");
    CHECK(eb200::cmdGain(true, 40) == "GCON:MODE AGC\n" && eb200::cmdGain(false, 30) == "GCON:MODE MGC\nGCON 80\n");
    CHECK(eb200::cmdTraceOn(true, "10.0.0.2", 4000) == "TRAC:UDP:TAG:ON \"10.0.0.2\",4000,IF\nTRAC:UDP:FLAG:ON \"10.0.0.2\",4000,\"SWAP\",\"OPT\"\n");
    CHECK(eb200::cmdTraceDelete(false, "10.0.0.2", 4000) == "TRAC:TCP:DEL \"10.0.0.2\",4000\n");
}

// ------------------------------------------------------------------ the fake receiver

struct Fake {
    int port = 0;
    sock_t ls = kBadSock, lsData = kBadSock, udp = kBadSock;
    std::thread th;
    std::atomic<bool> run{true}, drop{false}, junk{false}, hangUp{false};
    std::atomic<bool> silent{false}, noRate{false}, badLength{false}, foreign{false};
    std::atomic<int> foreignSent{0};
    sock_t other = kBadSock;   // a second address of this machine, where there is one
    std::atomic<int> dropped{0}, clients{0};
    std::mutex mu;
    std::string log;

    static sock_t listenOn(int p, int& got) {
        sock_t s = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = htons((uint16_t)p);
        socklen_t n = sizeof a;
        if (bind(s, (sockaddr*)&a, sizeof a) != 0 || listen(s, 4) != 0 || getsockname(s, (sockaddr*)&a, &n) != 0) { sockClose(s); return kBadSock; }
        got = ntohs(a.sin_port);
        return s;
    }
    bool start() {
        netInit();
        for (int i = 0; i < 100 && lsData == kBadSock; i++) {
            if (ls != kBadSock) sockClose(ls);
            ls = listenOn(0, port);
            int p2 = 0;
            if (ls != kBadSock && port < 65500) lsData = listenOn(port + 10, p2);
        }
        udp = socket(AF_INET, SOCK_DGRAM, 0);
        if (lsData == kBadSock || udp == kBadSock) return false;
        other = socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        inet_pton(AF_INET, "127.0.0.2", &a.sin_addr);
        if (bind(other, (sockaddr*)&a, sizeof a) != 0) { sockClose(other); other = kBadSock; }
        th = std::thread([this] { serve(); });
        return true;
    }
    void stop() {
        run = false;
        if (th.joinable()) th.join();
        sockClose(ls); sockClose(lsData); sockClose(udp);
        if (other != kBadSock) sockClose(other);
    }
    std::string commands() { std::lock_guard<std::mutex> lk(mu); return log; }
    bool saw(const std::string& c) { for (int i = 0; i < 200; i++, nap(5)) if (commands().find(c) != std::string::npos) return true; return false; }
    void clearLog() { std::lock_guard<std::mutex> lk(mu); log.clear(); }

    void serve() {
        while (run) {
            if (!sockWaitReadable(ls, 50)) continue;
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) continue;
            clients++;
            session(c);
            sockClose(c);
        }
    }
    void session(sock_t c) {
        std::string line;
        sock_t d = kBadSock;
        sockaddr_in to{};
        bool on = false, tcp = false, little = false, stuck = false;
        int bits = 0;
        double phase = 0, band = 500000;
        uint16_t seq = 65500;   // wraps during the test
        unsigned k = 0;
        std::mt19937 r(2);
        const auto send1 = [&](const std::vector<uint8_t>& v) {
            if (!tcp) sendto(udp, (const char*)v.data(), (int)v.size(), 0, (const sockaddr*)&to, sizeof to);
            else if (d != kBadSock) {
                for (size_t at = 0; at < v.size();) {
                    const long long n = send(d, (const char*)v.data() + at, (int)(v.size() - at), 0);
                    if (n <= 0) break;
                    at += (size_t)n;
                }
            }
        };
        while (run) {
            if (hangUp.exchange(false)) break;
            if (d == kBadSock && sockWaitReadable(lsData, 0)) d = accept(lsData, nullptr, nullptr);
            if (sockWaitReadable(c, 2)) {
                char b[512];
                const long long n = sockRecv(c, b, sizeof b);
                if (n <= 0) break;
                for (long long i = 0; i < n; i++) {
                    if (b[i] != '\n') { line += b[i]; continue; }
                    { std::lock_guard<std::mutex> lk(mu); log += line + "\n"; }
                    std::string reply;
                    if (line == "*IDN?") reply = "Rohde&Schwarz,PR100,000,fake\n";
                    else if (line == "BAND? MAX") reply = "500000\n";
                    else if (line == "BAND?") reply = std::to_string((long)band) + "\n";
                    else if (line.compare(0, 5, "BAND ") == 0) band = atof(line.c_str() + 5);
                    else if (line == "SYST:IF:REM:MODE SHORT") bits = 16;
                    else if (line == "SYST:IF:REM:MODE LONG") bits = 32;
                    else if (line == "SYST:IF:REM:MODE OFF") bits = 0;
                    else if (line.find(":TAG:ON ") != std::string::npos) {
                        tcp = line.compare(0, 8, "TRAC:TCP") == 0;
                        const size_t q = line.find('"'), q2 = line.find('"', q + 1);
                        to.sin_family = AF_INET;
                        inet_pton(AF_INET, line.substr(q + 1, q2 - q - 1).c_str(), &to.sin_addr);
                        to.sin_port = htons((uint16_t)atoi(line.c_str() + q2 + 2));
                        on = true;
                    } else if (line.find(":FLAG:ON ") != std::string::npos) little = line.find("SWAP") != std::string::npos && !tcp;   // TCP: big endian
                    if (!reply.empty() && !silent) send(c, reply.data(), (int)reply.size(), 0);
                    line.clear();
                }
            }
            if (!on || !bits || stuck) continue;
            if (tcp && badLength.exchange(false)) {   // a header that asks for 64 KB, and then nothing
                std::vector<uint8_t> h;
                put(h, 0x000EB200, 4, false); put(h, 30, 2, false); put(h, 2, 2, false); put(h, seq, 2, false); put(h, 0, 6, false);
                put(h, 901, 2, false); put(h, 0xffff, 2, false);
                send1(h);
                stuck = true;
                continue;
            }
            const uint16_t s = seq++;
            if (drop && ++k % 8 == 0) { phase += kTwoPi * kTone / kRate * kPairs; dropped++; continue; }
            if (junk) {
                std::vector<uint8_t> g(1 + r() % 3000);
                for (auto& x : g) x = (uint8_t)r();
                double p2 = 0;
                if (!tcp) {
                    send1(g);
                    auto cut = packet(s, bits, little, p2);
                    cut.resize(20 + r() % (cut.size() - 20));
                    send1(cut);
                    send1(packet(s, bits, little, p2, 16, 501));   // another stream
                } else if (++k % 4 == 0) send1(g);   // garbage between packets
            }
            if (foreign && !tcp && other != kBadSock) {   // the same number first, from somebody else: a constant instead of the tone
                double p2 = 0;
                auto x = packet(s, bits, little, p2);
                std::fill(x.begin() + 72, x.end(), (uint8_t)0x20);
                sendto(other, (const char*)x.data(), (int)x.size(), 0, (const sockaddr*)&to, sizeof to);
                foreignSent++;
            }
            send1(packet(s, bits, little, phase, kPairs, 901, noRate ? 0 : 44, band));
        }
        if (d != kBadSock) sockClose(d);
    }
};

// ------------------------------------------------------------------ the source

struct Heard { size_t n = 0, zeros = 0; double hz = 0, amp = 0; };
static Heard listenFor(IqRing& ring, size_t want) {
    std::vector<cf32> buf(65536);
    while (ring.read(buf.data(), buf.size())) {}   // what waited is old
    std::vector<cf32> all;
    for (int i = 0; i < 1000 && all.size() < want; i++) {
        const size_t g = ring.read(buf.data(), buf.size());
        all.insert(all.end(), buf.begin(), buf.begin() + g);
        if (!g) nap(5);
    }
    Heard h;
    h.n = all.size();
    std::complex<double> turn = 0;
    double power = 0;
    for (size_t i = 0; i < all.size(); i++) {
        const std::complex<double> x(all[i]);
        if (std::norm(x) == 0) { h.zeros++; continue; }
        power += std::norm(x);
        if (i) turn += x * std::conj(std::complex<double>(all[i - 1]));
    }
    h.hz = std::arg(turn) / kTwoPi * kRate;
    h.amp = std::sqrt(power / std::max<size_t>(1, h.n - h.zeros));
    return h;
}
static void checkTone(const Heard& h) {
    CHECK(h.n >= 100000);
    CHECK(std::fabs(h.hz - kTone) < 100);
    CHECK(std::fabs(h.amp - kAmp) < 0.005);
}

static void testSource(Fake& f, const std::string& transport, const std::string& bits) {
    fprintf(stderr, "-- %s, %s bit\n", transport.c_str(), bits.c_str());
    f.clearLog();
    auto src = makeSource(eb200Device("127.0.0.1", f.port));
    CHECK(src != nullptr);
    IqRing ring(1u << 22);
    TuneSettings s;
    s.sampleRate = 600e3; s.centerHz = 100e6; s.gainDb = 30;
    s.radio["transport"] = transport; s.radio["bits"] = bits;
    std::string err;
    CHECK(src->start(s, ring, err));
    if (!err.empty()) fprintf(stderr, "start: %s\n", err.c_str());
    CHECK(src->sampleRate() == kRate);
    const std::string T = transport == "tcp" ? "TCP" : "UDP";
    for (const std::string& c : {std::string("FREQ 100000000\n"), std::string("BAND 500000\n"), std::string("INP:ATT:AUTO ON\n"), std::string("GCON:MODE MGC\nGCON 80\n"),
                                "SYST:IF:REM:MODE " + std::string(bits == "32" ? "LONG\n" : "SHORT\n"), "TRAC:" + T + ":TAG:ON \"127.0.0.1\","})
        CHECK(f.saw(c));
    checkTone(listenFor(ring, 150000));

    s.centerHz = 101.5e6; s.radio["att"] = "on"; s.radio["gainmode"] = "agc";
    CHECK(src->retune(s, err));
    CHECK(f.saw("FREQ 101500000\n") && f.saw("INP:ATT:STAT ON\n") && f.saw("GCON:MODE AGC\n"));

    s.sampleRate = 100e3;   // a narrower bandwidth: the stream is restarted
    CHECK(src->retune(s, err));
    CHECK(f.saw("BAND 120000\n"));
    checkTone(listenFor(ring, 120000));

    CHECK(src->statusNote().empty());
    f.dropped = 0; f.drop = true;
    const Heard lossy = listenFor(ring, 200000);
    f.drop = false;
    checkTone(lossy);
    CHECK(lossy.zeros >= 5 * kPairs && lossy.zeros % kPairs == 0);   // whole packets of silence
    CHECK(lossy.zeros < lossy.n / 4);
    CHECK(src->statusNote().find("lost") != std::string::npos);

    f.junk = true;
    checkTone(listenFor(ring, 150000));
    f.junk = false;

    if (f.other != kBadSock && transport == "udp") {
        f.foreignSent = 0; f.foreign = true;
        checkTone(listenFor(ring, 150000));
        f.foreign = false;
        CHECK(f.foreignSent > 0);
    }

    if (transport == "tcp") {   // the stall time ends the wait for a packet that never comes
        const int was = f.clients;
        f.badLength = true;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 1000 && f.clients == was; i++) nap(10);
        CHECK(f.clients == was + 1);
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(8));
        nap(300);
        checkTone(listenFor(ring, 150000));
    }

    const int before = f.clients;
    f.hangUp = true;
    for (int i = 0; i < 1000 && f.clients == before; i++) nap(10);
    CHECK(f.clients == before + 1);
    nap(300);
    checkTone(listenFor(ring, 150000));

    f.clearLog();
    src->stop();
    CHECK(f.saw("TRAC:" + T + ":DEL \"127.0.0.1\",") && f.saw("SYST:IF:REM:MODE OFF\n"));
}

static double secondsSince(std::chrono::steady_clock::time_point t0) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }

// No sample rate in the stream: taken from the bandwidth, without waiting out the stall time
static void testNoRate(Fake& f) {
    fprintf(stderr, "-- no rate in the stream\n");
    f.noRate = true;
    auto src = makeSource(eb200Device("127.0.0.1", f.port));
    IqRing ring(1u << 22);
    TuneSettings s;
    s.sampleRate = 600e3; s.centerHz = 100e6;
    std::string err;
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(src->start(s, ring, err));
    CHECK(secondsSince(t0) < 2.5);
    CHECK(src->sampleRate() == kRate);
    checkTone(listenFor(ring, 150000));
    src->stop();
    f.noRate = false;
}

// A device that takes the connection and says nothing: start() fails in bounded time; while a lost radio is opened again, stop() is quick
static void testSilent(Fake& f) {
    fprintf(stderr, "-- silent device\n");
    auto src = makeSource(eb200Device("127.0.0.1", f.port));
    IqRing ring(1u << 22);
    TuneSettings s;
    s.sampleRate = 600e3; s.centerHz = 100e6;
    std::string err;
    f.silent = true;
    auto t0 = std::chrono::steady_clock::now();
    CHECK(!src->start(s, ring, err));
    CHECK(!err.empty());
    CHECK(secondsSince(t0) < 15);
    src->stop();
    f.silent = false;

    CHECK(src->start(s, ring, err));
    const int was = f.clients;
    f.silent = true;
    f.hangUp = true;
    for (int i = 0; i < 1000 && f.clients == was; i++) nap(10);
    CHECK(f.clients == was + 1);
    nap(300);   // inside the wait for *IDN?
    t0 = std::chrono::steady_clock::now();
    src->stop();
    CHECK(secondsSince(t0) < 1.5);
    f.silent = false;
}

int main() {
#ifndef _WIN32
    signal(SIGPIPE, SIG_IGN);
#endif
    testParser();
    testCommands();
    Fake f;
    CHECK(f.start());
    testSource(f, "udp", "16");
    testSource(f, "udp", "32");
    testSource(f, "tcp", "16");
    testSource(f, "tcp", "32");
    testNoRate(f);
    testSilent(f);
    if (f.other == kBadSock) fprintf(stderr, "note: no 127.0.0.2 on this system, datagrams from a foreign address were not tried\n");
    const int dead = f.port;
    f.stop();
    {   // nobody there: an error, soon, and no hang
        auto src = makeSource(eb200Device("127.0.0.1", dead));
        IqRing ring(1u << 16);
        TuneSettings s;
        std::string err;
        const auto t0 = std::chrono::steady_clock::now();
        CHECK(!src->start(s, ring, err));
        CHECK(!err.empty());
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(15));
    }
    {   // the list of network radios: its text, names, default port and device entry
        NetRadio nr;
        nr.type = NetRadio::RsEb200; nr.host = "192.168.1.20";
        const std::string text = netRadiosToString({nr});
        CHECK(text == "eb200,192.168.1.20,0" || text == "eb200,192.168.1.20,5555");
        const auto back = netRadiosFromString(text);
        CHECK(back.size() == 1 && back[0].type == NetRadio::RsEb200 && back[0].host == nr.host);
        CHECK(netRadioDefaultPort(NetRadio::RsEb200) == 5555 && std::string(netRadioTypeName(NetRadio::RsEb200)) == "R&S PR100 / EB200");
        CHECK(std::string(netRadioTypeName(NetRadio::OnAirServer)) == "OnAir server");
        const auto devs = netRadioDevices({nr});
        CHECK(devs.size() == 1 && devs[0].board == "eb200" && devs[0].nativeArgs == "192.168.1.20:5555");
    }
    if (fails) { fprintf(stderr, "%d failure(s)\n", fails); return 1; }
    printf("eb200: all passed\n");
    return 0;
}
