// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Quansheng KScope protocol: the frames OnAir sends are byte for byte the ones of the protocol document, the parser finds frames among other
// bytes and drops a bad sum, a level byte is dBm + 160, and the Scope fills its sweep from POINTS sent by a fake radio over an in-memory port.
#include "dect2/kscope/kscope.h"
#include "dect2/esp32/esp32_port.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
using namespace dect2;
using namespace dect2::kscope;
#include "../common/test_util.h"

using Bytes = std::vector<uint8_t>;

namespace {
// the radio side: what OnAir wrote, and bytes queued for OnAir to read. Shared, because Scope::close() destroys the port it owns and the
// test reads what was written after that.
struct Wire {
    std::mutex mu; Bytes written; std::deque<uint8_t> toRead;
    void push(const Bytes& b) { std::lock_guard<std::mutex> lk(mu); toRead.insert(toRead.end(), b.begin(), b.end()); }
};
struct FakePort : esp32::SerialPort {
    std::shared_ptr<Wire> w;
    explicit FakePort(std::shared_ptr<Wire> wire) : w(std::move(wire)) {}
    bool write(const uint8_t* p, size_t n) override { std::lock_guard<std::mutex> lk(w->mu); w->written.insert(w->written.end(), p, p + n); return true; }
    int read(uint8_t* p, size_t n, int timeoutMs) override {
        { std::lock_guard<std::mutex> lk(w->mu); if (!w->toRead.empty()) { size_t k = 0; while (k < n && !w->toRead.empty()) { p[k++] = w->toRead.front(); w->toRead.pop_front(); } return (int)k; } }
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeoutMs, 5)));
        return 0;
    }
    void close() override {}
    std::string name() const override { return "fake"; }
};
}  // namespace

int main() {
    // ---- frames, as docs/PROTOCOL.md of KScope writes them
    CHECK(helloFrame() == (Bytes{0xAB, 0xCD, 0x01, 0x00, 0x01}), "HELLO is AB CD 01 00 01");
    {
        const Bytes r = rangeFrame(433.5e6, 12500, 101, Normal);   // 43350000 in 10 Hz, step 1250, 101 channels
        const Bytes want = frame(Range, {0xF0, 0x77, 0x95, 0x02, 0xE2, 0x04, 0x65, 0x00, 0x01});
        CHECK(r == want, "RANGE 433.5 MHz, 12.5 kHz, 101 channels");
        CHECK(r.size() == 14 && r[3] == 9, "RANGE payload is 9 bytes");
        uint8_t sum = 0; for (size_t i = 2; i + 1 < r.size(); i++) sum = (uint8_t)(sum + r[i]);
        CHECK(sum == r.back(), "the sum covers type, length and payload");
    }
    CHECK(rangeFrame(118e6, 25000.0 / 3, 10, Fast)[8] == (833 & 0xFF) && rangeFrame(118e6, 25000.0 / 3, 10, Fast)[9] == (833 >> 8), "8.33 kHz is step code 833");
    CHECK(std::fabs(channelHz(118e6, 25000.0 / 3, 3) - (118e6 + 25000)) < 0.5, "three 8.33 kHz channels are 25 kHz");
    CHECK(std::fabs(channelHz(118e6, 25000.0 / 3, 1) - (118e6 + 8330)) < 0.5, "the first 8.33 kHz step is 8330 Hz, as the radio rounds it");
    CHECK(listenFrame(145.5e6, true) == frame(Listen, {0xF0, 0x03, 0xDE, 0x00, 0x01}), "LISTEN 145.5 MHz AM");

    // ---- parser: frames among audio bytes and noise; a bad sum is not a frame
    {
        Parser p;
        Bytes s = {0xA5, 0x5A, 0x11, 0x24, 0xAB, 0x00};   // audio header and a lone AB
        const Bytes pts = frame(Points, {0x40, 0x02, 0x00, 0x03, 160 - 100, 0, 160 - 47});
        s.insert(s.end(), pts.begin(), pts.end());
        Bytes bad = frame(Points, {0x00, 0x00, 0x00, 0x01, 50}); bad.back() ^= 0xFF;
        s.insert(s.end(), bad.begin(), bad.end());
        const Bytes h = helloFrame();
        s.insert(s.end(), h.begin(), h.end());
        // fed in two pieces, cut inside the POINTS frame
        p.feed(s.data(), 9); p.feed(s.data() + 9, s.size() - 9);
        uint8_t t; Bytes pl;
        CHECK(p.next(t, pl) && t == Points, "the POINTS frame is found after other bytes");
        PointsMsg m;
        CHECK(parsePoints(pl, m) && m.first == 2 && m.dbm.size() == 3 && m.last && !m.list, "POINTS header: first 2, three levels, the last frame");
        CHECK(m.dbm.size() == 3 && m.dbm[0] == -100.f && std::isnan(m.dbm[1]) && m.dbm[2] == -47.f, "levels are dBm + 160, 0 not measured");
        CHECK(p.next(t, pl) && t == Hello, "the frame with a bad sum is skipped, the next one is found");
        CHECK(!p.next(t, pl), "nothing left");
    }

    // ---- the Scope over a fake radio
    {
        auto r = std::make_shared<Wire>();
        Scope sc;
        CHECK(sc.open(std::make_unique<FakePort>(r)), "opens over the fake port");
        CHECK(sc.setRange(144e6, 146e6, 25000, Normal), "asks for 144 - 146 MHz in 25 kHz");
        CHECK(sc.sweep().dbm.size() == 81, "81 channels");
        r->push(frame(Points, {0x00, 0x00, 0x00, 0x02, 60, 61}));
        r->push(frame(Points, {0x40, 80, 0x00, 0x01, 113}));
        Sweep s;
        for (int i = 0; i < 200; i++) { s = sc.sweep(); if (s.sweeps >= 1) break; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
        CHECK(s.sweeps == 1, "one whole sweep after the last frame");
        CHECK(s.dbm.size() == 81 && s.dbm[0] == -100.f && s.dbm[1] == -99.f && s.dbm[80] == -47.f && std::isnan(s.dbm[40]), "levels land on their channels");
        CHECK(sc.listen(145.5e6, false), "listen");
        sc.close();
        std::lock_guard<std::mutex> lk(r->mu);
        const Bytes h = helloFrame(), lf = listenFrame(145.5e6, false), st = stopFrame();
        auto has = [&](const Bytes& f) { for (size_t i = 0; i + f.size() <= r->written.size(); i++) if (std::equal(f.begin(), f.end(), r->written.begin() + (long)i)) return true; return false; };
        CHECK(has(h) && has(rangeFrame(144e6, 25000, 81, Normal)) && has(lf) && has(st), "HELLO, RANGE, LISTEN and STOP were sent");
    }
    return testSummary("kscope_proto");
}
