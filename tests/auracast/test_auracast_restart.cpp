// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Auracast receiver: a broadcaster that starts its BIG anew (another seed access address, another session key, a counter that jumps, another periodic
// train), one that is gone for 10 s and returns, one whose BIG stops while its periodic train goes on, and two broadcasters of which one restarts.
#include "dect2/auracast/auracast_gen.h"
#include "dect2/auracast/auracast_lc3.h"
#include "dect2/auracast/auracast_rx.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {
// The LC3 library's stand-in: it counts the decoders made and the frames concealed
int gPlc = 0, gSetups = 0;
unsigned fakeSize(int, int) { return 16; }
void* fakeSetup(int, int, int, void* mem) { gSetups++; return mem; }
int fakeDecode(void*, const void* in, int, int, void* pcm, int stride) {
    for (int i = 0; i < 480; i++) static_cast<float*>(pcm)[i * stride] = in ? 1.f : -1.f;
    if (!in) gPlc++;
    return in ? 0 : 1;
}

auracast::GenConfig mk(double seconds, uint64_t firstEvent, uint32_t seedAa) {
    auracast::GenConfig g;
    g.seconds = seconds; g.cfoHz = 40e3;
    auracast::BigInfo& i = g.big.info;
    g.big.on = true; g.big.sduLen = 100; g.big.firstEvent = firstEvent;
    i.numBis = 2; i.nse = 1; i.bn = 1; i.irc = 1; i.maxPdu = 100; i.isoIntervalUnits = 16; i.subInterval = 1200; i.bisSpacing = 1200;
    i.seedAa = seedAa; i.baseCrcInit = 0xA5C3; i.sduInterval = 20000; i.maxSdu = 100; i.chMap = 1ull << 10 | 1ull << 11;
    return g;
}
constexpr uint32_t kSeedA = 0x78E52493, kSeedB = 0x5A3C96E1;

struct Run {
    AuracastReceiver rx; std::vector<AuracastSdu> sdus; double at = 0;    // at: seconds fed
    explicit Run(const auracast::GenConfig& g) { rx.configure(g.rate, g.centerHz); }
    void feed(const std::vector<cf32>& x, double rate) {
        for (size_t i = 0; i < x.size(); i += 4096) rx.feed(x.data() + i, std::min<size_t>(4096, x.size() - i));
        at += (double)x.size() / rate;
        for (auto& u : rx.takeSdus()) sdus.push_back(std::move(u));
    }
    void silence(double s, double rate) { const std::vector<cf32> z((size_t)(rate * 0.25)); for (double t = 0; t < s - 1e-9; t += 0.25) feed(z, rate); }
    AuracastBroadcast bc(size_t k = 0) const { const auto v = rx.broadcasts(); return k < v.size() ? v[k] : AuracastBroadcast(); }
};
// Of the SDUs of broadcast bc from second t on: how many, how many are not those of g, and when the first came
struct Count { int n = 0, wrong = 0; double first = -1; };
Count count(const Run& r, double t, const auracast::GenConfig& g, int bc = 0) {
    Count c;
    for (const auto& u : r.sdus) if (u.broadcast == bc && u.timeSec >= t) {
        if (c.first < 0) c.first = u.timeSec - t;
        c.n++;
        if (u.index < g.big.firstEvent || u.index > g.big.firstEvent + 400 || u.data != auracast::testSdu(u.bis, u.index, g)) c.wrong++;
    }
    return c;
}
// g1, then g2 without a pause. least: SDUs of the second part
void restart(const char* what, const auracast::GenConfig& g1, const auracast::GenConfig& g2, int least, const std::function<void(AuracastReceiver&)>& before = {}) {
    gPlc = gSetups = 0;
    Run r(g1);
    if (before) before(r.rx);
    r.feed(auracast::makeCapture(g1), g1.rate);
    const AuracastBroadcast a = r.bc();
    const Count c1 = count(r, 0, g1);
    const double t = r.at; const int setups = gSetups;
    r.feed(auracast::makeCapture(g2), g2.rate);
    const AuracastBroadcast b = r.bc();
    const Count c2 = count(r, t, g2);
    printf("%-46s %3d SDUs, then %3d (%d wrong) from %.3f s on; %d concealed; %s\n", what, c1.n, c2.n, c2.wrong, c2.first, gPlc, b.audioStatus.c_str());
    CHECK(c1.n >= 40 && c1.wrong == 0 && (a.bigLocked || a.bigTerminated), "%s: the first BIG gives %d SDUs, %d wrong", what, c1.n, c1.wrong);
    CHECK(c2.n >= least && c2.wrong == 0 && c2.first < 1, "%s: %d SDUs after the restart, %d wrong, the first after %.2f s", what, c2.n, c2.wrong, c2.first);
    CHECK(b.bigLocked && !b.bigTerminated && b.audioStatus.find("LC3 sound") == 0, "%s: status '%s'", what, b.audioStatus.c_str());
    CHECK(gPlc == 0 && setups == 2 && gSetups == 4, "%s: %d frames concealed, %d decoders", what, gPlc, gSetups);
    CHECK(r.rx.broadcasts().size() == 1, "%s: %d broadcasts", what, (int)r.rx.broadcasts().size());
}
void encrypt(auracast::GenConfig& g, uint8_t salt, const char* code) {
    auracast::BigInfo& i = g.big.info;
    i.encrypted = true; g.big.broadcastCode = code; g.features |= 1; i.maxPdu = 100;
    for (int k = 0; k < 8; k++) i.giv[k] = (uint8_t)(salt + k * 3);
    for (int k = 0; k < 16; k++) i.gskd[k] = (uint8_t)(salt * 5 + k * 11);
}
}

int main() {
    auracast::Lc3Api api; api.decoderSize = fakeSize; api.setupDecoder = fakeSetup; api.decode = fakeDecode;
    auracast::lc3SetApiForTest(&api);

    // plain: events 5000 and on, then 3 and on
    restart("another seed address, counter from 3", mk(0.5, 5000, kSeedA), mk(1.5, 3, kSeedB), 130);
    restart("the same address, counter from 3", mk(0.5, 5000, kSeedA), mk(1.5, 3, kSeedA), 130);
    restart("the same address, counter ahead", mk(0.5, 100, kSeedA), mk(1.5, 70000, kSeedA), 130);
    { auto g = mk(1.5, 5020, kSeedB); restart("another address, counter goes on", mk(0.5, 5000, kSeedA), g, 130); }
    { auto g = mk(1.5, 3, kSeedB); g.syncAa = 0x6B1D93C5; g.syncCrcInit = 0x55AA01; restart("another periodic train", mk(0.5, 5000, kSeedA), g, 130); }
    { auto g = mk(1.5, 3, kSeedB); g.syncCrcInit = 0x55AA01; restart("the train's address with another CRC", mk(0.5, 5000, kSeedA), g, 130); }
    { auto a = mk(0.8, 5000, kSeedA); a.big.terminateEvent = 5026; restart("after BIG_TERMINATE_IND", a, mk(1.5, 3, kSeedB), 130); }

    // encrypted, the user's own code; then another code, which is not the user's
    {
        auto a = mk(0.5, 5000, kSeedA), b = mk(1.5, 3, kSeedB), c = mk(1.5, 5025, kSeedA);
        encrypt(a, 0x21, "Gate 12"); encrypt(b, 0x7C, "Gate 12"); encrypt(c, 0x7C, "Gate 12");
        const auto code = [&](AuracastReceiver& rx) { rx.setBroadcastCode(a.broadcastId, "Gate 12"); };
        restart("encrypted, new address and key", a, b, 130, code);
        restart("encrypted, only the key is new", a, c, 130, code);
        encrypt(b, 0x7C, "Gate 13");
        Run r(a); code(r.rx);
        r.feed(auracast::makeCapture(a), a.rate); const double t = r.at;
        r.feed(auracast::makeCapture(b), b.rate);
        CHECK(count(r, t, b).n == 0 && r.bc().audioStatus.find("does not fit") != std::string::npos, "another code: %d SDUs, status '%s'", count(r, t, b).n, r.bc().audioStatus.c_str());
        r.rx.setBroadcastCode(a.broadcastId, "Gate 13");
        auto d = b; d.big.firstEvent = 78;
        r.feed(auracast::makeCapture(d), d.rate);
        CHECK(count(r, t + 1.5, d).n >= 130 && r.bc().audioStatus.find("LC3 sound") == 0, "the new code typed in: %d SDUs, status '%s'", count(r, t + 1.5, d).n, r.bc().audioStatus.c_str());
    }

    // gone for 10 s, and back as if it had never been away: event 500 is 10 s after event 0
    {
        gPlc = 0;
        const auto a = mk(0.5, 1000, kSeedA), b = mk(1.5, 1000 + 525, kSeedA);
        Run r(a);
        r.feed(auracast::makeCapture(a), a.rate);
        r.silence(10, a.rate);
        const AuracastBroadcast m = r.bc(); const double t = r.at;
        r.feed(auracast::makeCapture(b), b.rate);
        const Count c = count(r, t, b); const AuracastBroadcast e = r.bc();
        printf("%-46s %d SDUs (%d wrong) from %.3f s on; lost %d; %d concealed\n", "gone for 10 s", c.n, c.wrong, c.first, (int)e.bisLostSdus, gPlc);
        CHECK(!m.bigLocked && e.bigLocked && c.n >= 130 && c.wrong == 0 && c.first < 1, "gone for 10 s: %d SDUs, %d wrong, the first after %.2f s", c.n, c.wrong, c.first);
        CHECK(e.bisLostSdus <= 2 * 160 && gPlc == 0, "gone for 10 s: %d SDUs lost, %d frames concealed", (int)e.bisLostSdus, gPlc);
    }

    // the BIG stops while the periodic train goes on without its BIGInfo; then a new one
    {
        const auto a = mk(0.5, 5000, kSeedA), c = mk(1.0, 3, kSeedA);
        auto none = mk(1.5, 0, kSeedA); none.big.on = false; none.noBigInfo = true;
        Run r(a);
        r.feed(auracast::makeCapture(a), a.rate);
        r.feed(auracast::makeCapture(none), none.rate);
        const AuracastBroadcast m = r.bc(); const double t = r.at;
        printf("the BIG has stopped: %d periodic packets, status '%s'\n", m.periodics, m.audioStatus.c_str());
        CHECK(m.periodics > 90 && !m.bigLocked && !m.hasBig && m.audioStatus.find("ended") != std::string::npos, "the BIG has stopped: status '%s'", m.audioStatus.c_str());
        r.feed(auracast::makeCapture(c), c.rate);
        const Count n = count(r, t, c);
        CHECK(n.n >= 80 && n.wrong == 0 && r.bc().bigLocked && !r.bc().bigTerminated, "a new BIG after it stopped: %d SDUs, %d wrong", n.n, n.wrong);
    }

    // two broadcasters, 9 ms apart; the first restarts and the second must not notice
    {
        auto a = mk(0.5, 5000, kSeedA), b = mk(1.5, 3, kSeedB), o = mk(2.0, 900, 0x31D7A2C9);
        o.advA[0] = 0x77; o.broadcastId = 0x445566; o.syncAa = 0x6B1D93C5; o.sid = 5; o.snrDb = 99; o.big.startSec = 0.0165; o.big.info.baseCrcInit = 0x1D2E; a.seed = 2;
        auto x = auracast::makeCapture(a); const auto y = auracast::makeCapture(b), z = auracast::makeCapture(o);
        x.insert(x.end(), y.begin(), y.end());
        const size_t late = (size_t)(0.0031 * a.rate);
        for (size_t i = late; i < x.size(); i++) x[i] += z[i - late];
        Run r(a);
        r.feed(x, a.rate);
        const auto v = r.rx.broadcasts();
        CHECK(v.size() == 2, "two broadcasters: %d heard", (int)v.size());
        for (size_t k = 0; k < v.size(); k++) {
            const bool first = v[k].broadcastId == a.broadcastId;
            const Count c = first ? count(r, 0.5, b, (int)k) : count(r, 0, o, (int)k);
            printf("two broadcasters, the one that %-15s %d SDUs (%d wrong), lost %d\n", first ? "restarts:" : "goes on:", c.n, c.wrong, (int)v[k].bisLostSdus);
            CHECK(c.n >= (first ? 130 : 180) && c.wrong == 0 && v[k].bigLocked, "two broadcasters, %s: %d SDUs, %d wrong", first ? "restarted" : "going on", c.n, c.wrong);
        }
    }

    // a sync address nobody uses any more leaves the search list; it is heard again once an announcement names it
    {
        const auto g = mk(0.5, 100, kSeedA);
        const auto cap = auracast::makeCapture(g);
        const size_t from = (size_t)(0.0065 * g.rate), to = (size_t)(0.0115 * g.rate);   // the first periodic packet alone
        const std::vector<cf32> one(cap.begin() + (ptrdiff_t)from, cap.begin() + (ptrdiff_t)to);
        Run r(g);
        r.feed(cap, g.rate);
        r.silence(20, g.rate);
        const int p0 = r.bc().periodics;
        r.feed(one, g.rate); r.silence(0.25, g.rate);
        const int p1 = r.bc().periodics;
        r.silence(32, g.rate);
        r.feed(one, g.rate); r.silence(0.25, g.rate);
        const int p2 = r.bc().periodics;
        CHECK(p1 == p0 + 1 && p2 == p1, "the old address: %d packets, %d after 20 s, %d after 32 s more", p0, p1, p2);
        r.feed(cap, g.rate);
        CHECK(r.bc().periodics >= p2 + 23 && r.bc().bigLocked, "announced again: %d packets", r.bc().periodics - p2);
    }
    auracast::lc3SetApiForTest(nullptr);
    return testSummary("auracast_restart");
}
