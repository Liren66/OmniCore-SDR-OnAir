// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The RFspace NetSDR source (source_netsdr.cpp) against a fake receiver on localhost: identification, the exact bytes of every setting, the samples
// in 16 and 24 bits and in large and small packets, lost packets, refused settings, silence, a dropped connection, and the stop.
// The bytes are those of the published interface specification; it has not been tried on a real receiver.
#include "../../core/src/net/tcp_client.h"
#include "../../core/src/source/native_common.h"
#include "dect2/net/net_proto.h"
#include "dect2/net/netradio.h"
#include "dect2/net/onair_client.h"
#include <functional>
#include <string>

using namespace dect2;
using Bytes = std::vector<unsigned char>;

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

// waits for something that must happen; the end is only there so that a broken build does not hang for ever
static bool eventually(const std::function<bool()>& f) {
    for (int i = 0; i < 24000; i++) { if (f()) return true; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    return false;
}

struct FakeNetSdr {
    static constexpr double kAmp = 0.25;
    int port = 0;
    std::atomic<int> connections{0}, nakItem{-1}, skip{0}, late{0};
    std::atomic<bool> silent{false}, dropNow{false}, anonymous{false}, mute{false}, running{false};
    std::atomic<uint32_t> claimRate{0};   // not 0: the answer to the rate names this one
    std::atomic<bool> quit{false};
    std::atomic<int> startSeq{0};
    std::atomic<IqRing*> ring{nullptr};   // where the samples end up: the next few packets go out when the last ones arrived, so that a busy computer loses none

    FakeNetSdr() {
        netInit();
        listen_ = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        CHECK(::bind(listen_, (sockaddr*)&a, sizeof a) == 0 && ::listen(listen_, 4) == 0);
        socklen_t l = sizeof a;
        getsockname(listen_, (sockaddr*)&a, &l);
        port = ntohs(a.sin_port);
        udp_ = socket(AF_INET, SOCK_DGRAM, 0);
        th_ = std::thread([this] { serve(); });
    }
    ~FakeNetSdr() { quit = true; th_.join(); sockClose(listen_); sockClose(udp_); }
    bool got(const Bytes& m) { return count(m) > 0; }
    int count(const Bytes& m) { std::lock_guard<std::mutex> lk(mu_); return (int)std::count(log_.begin(), log_.end(), m); }
    void forget() { std::lock_guard<std::mutex> lk(mu_); log_.clear(); }

private:
    static Bytes str(Bytes h, const char* s) { h.insert(h.end(), s, s + strlen(s) + 1); h[0] = (unsigned char)h.size(); return h; }
    void answer(sock_t c, const Bytes& m) {
        const int item = m[2] | m[3] << 8;
        const bool ask = m[1] >> 5 == 1;
        Bytes r = m;
        r[1] &= 31;
        if (item == nakItem) r = {2, 0};
        else if (ask && item == 1) r = anonymous ? Bytes{2, 0} : str({0, 0, 1, 0}, "NetSDR");
        else if (ask && item == 2) r = str({0, 0, 2, 0}, "MT123456");
        else if (ask && item == 3) r = {6, 0, 3, 0, 0x11, 0x02};
        else if (ask && item == 4) r = m[4] == 3 ? Bytes{7, 0, 4, 0, 3, 1, 7} : Bytes{7, 0, 4, 0, m[4], 123, 0};
        else if (ask && item == 5) r = {5, 0, 5, 0, 0x0B};
        else if (ask && item == 0x0A) r = {6, 0, 0x0A, 0, 2, 0};
        else if (item == 0xC4) small_ = m[4] == 1;
        else if (item == 0xC5) { dest_ = {}; dest_.sin_family = AF_INET; dest_.sin_addr.s_addr = htonl((uint32_t)(m[4] | m[5] << 8 | m[6] << 16) | (uint32_t)m[7] << 24); dest_.sin_port = htons((uint16_t)(m[8] | m[9] << 8)); }
        else if (item == 0x18) { running = m[5] == 2; bits_ = m[6] & 0x80 ? 24 : 16; seq_ = startSeq; n_ = 0; }
        if (item == 0xB8 && claimRate && r.size() >= 9) for (int i = 0; i < 4; i++) r[5 + i] = (unsigned char)(claimRate >> (8 * i));
        if (!mute) sockSendAll(c, r.data(), r.size());
    }
    void sendPacket(bool really) {
        const int n = bits_ == 24 ? (small_ ? 64 : 240) : (small_ ? 128 : 256), len = 4 + n * bits_ / 4;
        Bytes p{(unsigned char)len, (unsigned char)(len >> 8 | 0x80), (unsigned char)seq_, (unsigned char)(seq_ >> 8)};
        for (int i = 0; i < n; i++, n_++)
            for (const double v : {std::cos(2 * M_PI * (double)(n_ % 8) / 8), std::sin(2 * M_PI * (double)(n_ % 8) / 8)}) {   // a tone an eighth of the rate above the centre
                const long x = std::lround(kAmp * v * (bits_ == 24 ? 8388608 : 32768));
                for (int b = 0; b < bits_ / 8; b++) p.push_back((unsigned char)(x >> (8 * b)));
            }
        seq_ = seq_ == 65535 ? 1 : seq_ + 1;
        if (really) sendto(udp_, (const char*)p.data(), (int)p.size(), 0, (sockaddr*)&dest_, sizeof dest_);
        if (really && late > 0) { late--; sendto(udp_, (const char*)last_.data(), (int)last_.size(), 0, (sockaddr*)&dest_, sizeof dest_); }   // the one before once more
        last_ = p;
    }
    void serve() {
        while (!quit) {
            if (!sockWaitReadable(listen_, 20)) continue;
            const sock_t c = accept(listen_, nullptr, nullptr);
            if (c == kBadSock) continue;
            connections++;
            running = false;
            Bytes in;
            while (!quit && !dropNow) {
                if (sockWaitReadable(c, 1)) {
                    unsigned char b[512];
                    const long long n = sockRecv(c, (char*)b, sizeof b);
                    if (n <= 0) break;
                    in.insert(in.end(), b, b + n);
                    while (in.size() >= 2 && in.size() >= in[0]) {
                        const Bytes m(in.begin(), in.begin() + in[0]);
                        in.erase(in.begin(), in.begin() + in[0]);
                        { std::lock_guard<std::mutex> lk(mu_); log_.push_back(m); }
                        answer(c, m);
                    }
                }
                IqRing* r = ring;
                const auto now = std::chrono::steady_clock::now();
                if (r && r->available() == lastFill_ && now - lastBurst_ < std::chrono::milliseconds(100)) continue;
                if (r) lastFill_ = r->available();
                lastBurst_ = now;
                if (running && !silent) for (int k = 0; k < 4; k++) { const bool lose = skip > 0; if (lose) skip--; sendPacket(!lose); }
            }
            dropNow = false;
            running = false;
            sockClose(c);
        }
    }
    sock_t listen_ = kBadSock, udp_ = kBadSock;
    std::thread th_;
    std::mutex mu_;
    std::vector<Bytes> log_;
    sockaddr_in dest_{};
    bool small_ = false;
    int bits_ = 24, seq_ = 0;
    uint64_t n_ = 0;
    size_t lastFill_ = 0;
    std::chrono::steady_clock::time_point lastBurst_{};
    Bytes last_{0, 0};
};

static void readIq(IqRing& r, std::vector<cf32>& v) {
    size_t at = 0;
    CHECK(eventually([&] { at += r.read(v.data() + at, v.size() - at); return at == v.size(); }));
}
// the tone, at its place and level; `quiet` samples may be silence that fills a gap (the phase must go on across it)
static void checkTone(const std::vector<cf32>& v, size_t quiet = 0) {
    std::complex<double> s;
    size_t zero = 0;
    double off = 0;
    for (size_t i = 0; i < v.size(); i++) {
        s += std::complex<double>(v[i]) * std::polar(1.0, -2 * M_PI * (double)(i % 8) / 8);
        if (v[i] == cf32(0.f, 0.f)) zero++;
        else off = std::max(off, std::fabs((double)std::abs(v[i]) - FakeNetSdr::kAmp));
    }
    if (zero != quiet) fprintf(stderr, "%zu silent samples, %zu expected\n", zero, quiet);
    CHECK(zero == quiet && off < 1e-4);
    CHECK(std::fabs(std::abs(s) / (double)(v.size() - zero) - FakeNetSdr::kAmp) < 1e-4);
}

static void wire() {
    uint16_t seq = 0;
    std::vector<cf32> v;
    Bytes p(388, 0);
    p[0] = 0x84; p[1] = 0x81; p[2] = 0x34; p[3] = 0x12;
    p[6] = 0x80;                                    // I = -8388608
    p[7] = 0xff; p[8] = 0xff; p[9] = 0x7f;          // Q = 8388607
    CHECK(native::netSdrParseIq(p.data(), p.size(), seq, v) == 24 && seq == 0x1234 && v.size() == 64);
    CHECK(v[0].real() == -1.f && v[0].imag() > 0.9999f && v[1] == cf32(0.f, 0.f));
    CHECK(!native::netSdrParseIq(p.data(), 200, seq, v) && !native::netSdrParseIq(p.data(), 3, seq, v));   // cut short
    p[1] = 0x01;
    CHECK(!native::netSdrParseIq(p.data(), p.size(), seq, v));   // not samples
    Bytes q(1028, 0);
    q[0] = 0x04; q[1] = 0x84; q[5] = 0x80; q[6] = 0xff; q[7] = 0x7f;
    CHECK(native::netSdrParseIq(q.data(), q.size(), seq, v) == 16 && v.size() == 256 && v[0].real() == -1.f && v[0].imag() > 0.9999f);
    CHECK(native::netSdrGap(5, 5) == 0 && native::netSdrGap(5, 8) == 3 && native::netSdrGap(5, 4) == -1);
    CHECK(native::netSdrGap(1, 1) == 0 && native::netSdrGap(65535, 1) == 1 && native::netSdrGap(65534, 2) == 3 && native::netSdrGap(1, 65535) == -1);

    NetRadio r;
    r.type = NetRadio::NetSdr;
    r.host = "192.168.1.20";
    CHECK(netRadioDefaultPort(r.type) == 50000 && netRadioPort(r) == 50000 && std::string(netRadioTypeName(r.type)) == "RFspace NetSDR");
    CHECK(std::string(netRadioTypeName(NetRadio::OnAirServer)) == "OnAir server");
    CHECK(netRadioDeviceName(r) == "RFspace NetSDR 192.168.1.20 (network)");
    r.port = 50001;
    CHECK(netRadiosFromString(netRadiosToString({r})) == std::vector<NetRadio>{r});
    std::string h;
    int pt = 0;
    CHECK(onairc::splitAddress("192.168.1.20:50001", h, pt) && h == "192.168.1.20" && pt == 50001);   // what the app does with a typed address
    CHECK(onairc::splitAddress("192.168.1.20", h, pt) && h == "192.168.1.20" && pt == 0);
    const DeviceInfo d = netRadioDevices({r}).at(0);
    CHECK(d.board == "netsdr" && d.nativeArgs == "192.168.1.20:50001" && !d.canTransmit && d.minRateHz == 32000 && d.maxRateHz == 2e6);
    CHECK(d.rateRanges.size() == 15 && d.rateRanges.front().first == 32000 && d.rateRanges.back().first == 2e6 && d.gainMinDb == -30 && d.gainMaxDb == 0);
}

static void run(int bits, bool tiny) {
    IqRing ring(1u << 21);
    FakeNetSdr f;
    f.startSeq = 65500;   // the count passes 65535 -> 1 early on
    NetRadio r;
    r.type = NetRadio::NetSdr;
    r.host = "127.0.0.1";
    r.port = f.port;
    std::string err;
    CHECK(probeNetRadio(r, 3000, err));
    CHECK(eventually([&] { return f.got({5, 0x20, 4, 0, 3}); }));
    CHECK(f.got({4, 0x20, 1, 0}) && f.got({4, 0x20, 2, 0}) && f.got({4, 0x20, 3, 0}) && f.got({4, 0x20, 0x0A, 0}) && f.got({5, 0x20, 4, 0, 1}));

    TuneSettings t;
    t.sampleRate = bits == 24 ? 1e5 : 1.9e6;
    t.centerHz = 14010000;
    t.gainDb = -20;
    if (tiny) t.radio["packets"] = "small";
    f.ring = &ring;
    auto src = native::makeNetSdr(netRadioDevices({r}).at(0));
    CHECK(src->start(t, ring, err));
    CHECK(err.empty());
    // the bytes of the specification's own examples: 14.010 MHz, 100 kHz, automatic filter
    CHECK(f.got({0x0A, 0, 0x20, 0, 0, 0x90, 0xC6, 0xD5, 0, 0}) && f.got({6, 0, 0x44, 0, 0, 0}) && f.got({6, 0, 0x38, 0, 0, 0xEC}));
    CHECK(f.got(bits == 24 ? Bytes{9, 0, 0xB8, 0, 0, 0xA0, 0x86, 1, 0} : Bytes{9, 0, 0xB8, 0, 0, 0x80, 0x84, 0x1E, 0}));   // 1.9 Msps asked: the next one up is 2
    CHECK(f.got({6, 0, 0x8A, 0, 0, 1}) && f.got({5, 0, 0xC4, 0, (unsigned char)tiny}));
    CHECK(std::fabs(src->sampleRate() - (bits == 24 ? 1e5 : 2e6)) < 1);
    const Bytes go{8, 0, 0x18, 0, 0x80, 2, (unsigned char)(bits == 24 ? 0x80 : 0), 0}, halt{8, 0, 0x18, 0, 0x80, 1, go[6], 0};
    CHECK(eventually([&] { return f.got(go); }));
    const size_t each = bits == 24 ? (tiny ? 64 : 240) : (tiny ? 128 : 256);
    std::vector<cf32> v(each * 64);
    readIq(ring, v);
    checkTone(v);
    CHECK(ring.lostAtSource() == 0);   // nor at 65535 -> 1

    // five packets lost: counted, and silent in their place; a packet that comes twice is not played again
    f.late = 3;
    f.skip = 5;
    CHECK(eventually([&] { return f.skip == 0 && f.late == 0 && ring.lostAtSource() > 0; }));
    const size_t have = ring.available();   // the loss is counted before its silence is written: a few packets more
    CHECK(eventually([&] { return ring.available() >= have + 16 * each; }));
    v.resize(ring.available() / 8 * 8);
    readIq(ring, v);
    CHECK(ring.lostAtSource() == 5 * each);
    checkTone(v, 5 * each);

    // tuned while it runs: only what changed is sent
    f.forget();
    t.centerHz = 7100000;
    t.gainDb = 0;
    CHECK(src->retune(t, err));
    CHECK(eventually([&] { return f.got({0x0A, 0, 0x20, 0, 0, 0x60, 0x56, 0x6C, 0, 0}) && f.got({6, 0, 0x38, 0, 0, 0}); }));
    CHECK(!f.got(go) && !f.got({6, 0, 0x44, 0, 0, 0}));
    // a refused setting does not end the stream
    f.nakItem = 0x38;
    t.gainDb = -30;
    CHECK(src->retune(t, err));
    CHECK(eventually([&] { return f.got({6, 0, 0x38, 0, 0, 0xE2}); }));
    ring.clear();
    v.assign(each * 32, {});
    readIq(ring, v);
    CHECK(f.connections == 2);   // the probe and this one
    f.nakItem = -1;

    // a new rate: stopped, set, started
    f.forget();
    t.sampleRate = 250000;
    CHECK(src->retune(t, err));
    CHECK(f.got(halt) && f.got({9, 0, 0xB8, 0, 0, 0x90, 0xD0, 3, 0}) && std::fabs(src->sampleRate() - 250000) < 1);

    // silence, then a dropped connection: opened again with the settings in use
    f.silent = true;
    CHECK(eventually([&] { return f.connections >= 3; }));
    f.silent = false;
    CHECK(eventually([&] { return f.running.load(); }));
    f.forget();
    f.dropNow = true;
    CHECK(eventually([&] { return f.connections >= 4 && f.running; }));
    CHECK(f.got({0x0A, 0, 0x20, 0, 0, 0x60, 0x56, 0x6C, 0, 0}) && f.got({9, 0, 0xB8, 0, 0, 0x90, 0xD0, 3, 0}));
    ring.clear();
    readIq(ring, v);

    double best = 1e9;   // the shortest of three stops: a busy computer may hold one up
    for (int k = 0; k < 3; k++) {
        if (k) CHECK(src->start(t, ring, err));
        CHECK(eventually([&] { return f.running.load(); }));
        f.forget();
        const auto t0 = std::chrono::steady_clock::now();
        src->stop();
        best = std::min(best, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        CHECK(eventually([&] { return f.got({8, 0, 0x18, 0, 0x80, 1, 0x80, 0}) || f.got({8, 0, 0x18, 0, 0x80, 1, 0, 0}); }));
    }
    CHECK(best < 1.0);
    printf("  %d bit, %s packets: ok (stop %.0f ms)\n", bits, tiny ? "small" : "large", best * 1e3);
}

static void refusals() {
    FakeNetSdr f;
    NetRadio r;
    r.type = NetRadio::NetSdr;
    r.host = "127.0.0.1";
    r.port = f.port;
    std::string err;
    f.anonymous = true;   // something else on that port
    CHECK(!probeNetRadio(r, 1000, err) && err.find("not as a NetSDR") != std::string::npos);
    f.anonymous = false;
    f.mute = true;   // takes the connection and never says a word
    err.clear();
    CHECK(!probeNetRadio(r, 500, err) && !err.empty());
    f.mute = false;
    f.nakItem = 0xB8;
    IqRing ring(1u << 16);
    TuneSettings t;
    t.sampleRate = 1e6; t.centerHz = 1e7;
    auto src = native::makeNetSdr(netRadioDevices({r}).at(0));
    err.clear();
    CHECK(!src->start(t, ring, err) && err.find("refused the sample rate") != std::string::npos);
    src->stop();
    f.nakItem = -1;
    for (const uint32_t claim : {4000000000u, 7u}) {   // a rate no receiver of this kind has: not believed
        f.claimRate = claim;
        err.clear();
        CHECK(src->start(t, ring, err) && std::fabs(src->sampleRate() - 1e6) < 1);
        src->stop();
    }
}

int main() {
    wire();
    run(24, false);
    run(24, true);
    run(16, false);
    run(16, true);
    refusals();
    printf("test_netsdr ok\n");
}
