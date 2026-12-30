// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi network monitor: the test signal through the receiver (wifi_gen.h, wifi_rx.h): two APs on channel 6, a bad FCS, carrier
// offsets of +-50 kHz, 12 dB SNR, a sample clock error, other sample rates (25, 24, 26 Msps), and noise alone.
#include "dect2/wifi/wifi_gen.h"
#include "dect2/wifi/wifi_proto.h"
#include "dect2/wifi/wifi_rx.h"
#include "dect2/wifi/wifi_tel.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::wifi;
#include "../common/test_util.h"

static WifiTelemetry run(WifiGenConfig c, double secs, double centerHz = 0) {
    WifiGenerator g(c);
    WifiReceiver r;
    r.configure(c.rate);
    r.setCenterHz(centerHz);
    std::vector<cf32> buf(65536);
    const size_t total = (size_t)(secs * c.rate);
    for (size_t done = 0; done < total; done += buf.size()) { g.generate(buf.data(), buf.size()); r.feed(buf.data(), buf.size()); }
    WifiTelemetry t;
    r.telemetry(t, 0);
    return t;
}

static const WifiAp* find(const WifiTelemetry& t, const char* bssid) {
    for (const auto& a : t.aps) if (a.bssid == bssid) return &a;
    return nullptr;
}

static bool twoAps(const WifiTelemetry& t, const char* what) {
    const WifiAp* h = find(t, "00:04:0E:12:34:56");
    const WifiAp* c = find(t, "FC:EC:DA:AB:CD:EF");
    bool ok = true;
    CHECK(h && h->ssid == "OnAir-Home" && h->security == Wpa2 && h->vendor == "AVM" && h->channel == 6 && h->interval == 100, "%s: home AP", what); ok &= h != nullptr;
    CHECK(c && c->ssid == "OnAir-Cafe" && c->security == Wpa2Wpa3 && c->vendor == "Ubiquiti" && c->channel == 6, "%s: cafe AP", what); ok &= c != nullptr;
    return ok;
}

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    {   // two APs, a hidden one, a probe response and a data frame on channel 6, clean
        WifiGenConfig c;
        c.snrDb = 30;
        c.frames = wifiTestSchedule();
        const WifiTelemetry t = run(c, 0.25, channelMhz(6) * 1e6);
        printf("  clean: %zu APs, %llu ok, %llu bad, %llu headers, SNR %.1f, offset %.0f Hz\n", t.aps.size(), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad,
               (unsigned long long)t.headersOk, t.snrDb, t.cfoHz);
        twoAps(t, "clean");
        const WifiAp* h = find(t, "00:04:0E:12:34:56");
        CHECK(h && h->beacons >= 12 && h->probeResps >= 12 && h->heardOn == 6 && h->rates == "1 2 5.5 11 6 9 12 18 24 36 48 54" && h->ciphers == "CCMP", "home details");
        const WifiAp* x = find(t, "02:11:22:33:44:55");
        CHECK(x && x->hidden && x->ssid.empty() && x->security == Open && x->interval == 200 && x->vendor == "local" && x->rates == "1 2 5.5 11", "hidden AP");
        CHECK(t.aps.size() == 3 && t.blocksBad == 0 && t.headersBad == 0, "%zu APs, %llu bad", t.aps.size(), (unsigned long long)t.blocksBad);
        CHECK(t.perType[2] >= 12 && t.perType[0] == t.beacons + t.probeResps && t.channel == 6, "data frames counted %llu", (unsigned long long)t.perType[2]);
        CHECK(t.snrDb > 20, "SNR %.1f", t.snrDb);
    }
    {   // a bad FCS is rejected, the good frames around it still decode
        WifiGenConfig c;
        c.frames = wifiTestSchedule();
        c.frames[1].badFcs = true;   // the cafe AP's beacon
        const WifiTelemetry t = run(c, 0.26);
        printf("  bad FCS: %zu APs, %llu ok, %llu bad\n", t.aps.size(), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        CHECK(!find(t, "FC:EC:DA:AB:CD:EF") && find(t, "00:04:0E:12:34:56") && t.blocksBad >= 8, "bad FCS: %llu rejected", (unsigned long long)t.blocksBad);
    }
    for (double cfo : {50e3, -50e3}) {   // carrier offset (some 20 ppm at 2.4 GHz) with 12 dB SNR
        WifiGenConfig c;
        c.snrDb = 12;
        c.cfoHz = cfo;
        c.frames = wifiTestSchedule();
        c.seed = 7;
        const WifiTelemetry t = run(c, 0.25);
        printf("  %+.0f kHz, 12 dB: %zu APs, %llu ok, %llu bad, SNR %.1f, offset %.1f kHz\n", cfo / 1e3, t.aps.size(), (unsigned long long)t.blocksOk,
               (unsigned long long)t.blocksBad, t.snrDb, t.cfoHz / 1e3);
        char w[32]; snprintf(w, sizeof w, "%+.0f kHz", cfo / 1e3);
        twoAps(t, w);
        CHECK(t.blocksOk >= 60 && t.blocksBad <= 2, "%s: %llu ok, %llu bad", w, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        CHECK(std::fabs(t.cfoHz - cfo) < 15e3, "%s: offset %.0f", w, t.cfoHz);
    }
    {   // a sample clock 25 ppm off and long frames: the timing tracker follows
        WifiGenConfig c;
        c.clockPpm = 25;
        c.snrDb = 20;
        c.frames = wifiTestSchedule();
        const uint8_t sta[6] = {0x3A, 0, 0, 0, 0, 9};
        WifiGenFrame big; big.mpdu = makeDataFrame(c.frames[0].mpdu.data() + 10, sta, 2000); big.gapSec = 0.001;
        c.frames.push_back(big);
        const WifiTelemetry t = run(c, 0.3);
        printf("  clock +25 ppm: %zu APs, %llu ok, %llu bad, %llu data\n", t.aps.size(), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, (unsigned long long)t.perType[2]);
        twoAps(t, "clock");
        CHECK(t.blocksBad == 0 && t.perType[2] >= 10, "clock: %llu bad, %llu data", (unsigned long long)t.blocksBad, (unsigned long long)t.perType[2]);
    }
    {   // another radio rate (resampled to 20 Msps)
        WifiGenConfig c;
        c.rate = 25e6;
        c.snrDb = 25;
        c.frames = wifiTestSchedule();
        const WifiTelemetry t = run(c, 0.26);
        printf("  25 Msps: %zu APs, %llu ok, %llu bad\n", t.aps.size(), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        twoAps(t, "25 Msps");
    }
    for (double rate : {24e6, 26e6}) {   // rates whose resampling once let a sidelobe phase take the header (4.1)
        WifiGenConfig c;
        c.rate = rate;
        c.snrDb = 25;
        c.clockPpm = rate > 25e6 ? 10 : -10;
        c.frames = wifiTestSchedule();
        const WifiTelemetry t = run(c, 0.26);
        char w[32]; snprintf(w, sizeof w, "%.0f Msps", rate / 1e6);
        printf("  %s: %zu APs, %llu ok, %llu bad, %llu headers bad\n", w, t.aps.size(), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, (unsigned long long)t.headersBad);
        for (const auto& a : t.aps) printf("    %s %s: %llu beacons, %llu probe responses\n", a.bssid.c_str(), a.ssid.c_str(), (unsigned long long)a.beacons, (unsigned long long)a.probeResps);
        printf("    data %llu, headers %llu good\n", (unsigned long long)t.perType[2], (unsigned long long)t.headersOk);
        twoAps(t, w);
        CHECK(t.blocksOk >= 60 && t.blocksBad <= 2, "%s: %llu ok, %llu bad", w, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    }
    {   // noise alone: nothing
        WifiGenConfig c;
        c.snrDb = 0;
        c.amp = 0.25;
        const WifiTelemetry t = run(c, 1.0);
        printf("  noise: %zu APs, %llu ok, %llu SFD hits, %llu headers\n", t.aps.size(), (unsigned long long)t.blocksOk, (unsigned long long)t.sfdHits, (unsigned long long)t.headersOk);
        CHECK(t.aps.empty() && t.blocksOk == 0 && t.headersOk == 0, "noise decoded something");
    }
    {   // broken and absurd samples between the frames: the receiver goes on; blocks of any length give the same frames; a weak frame right after a strong one
        WifiGenConfig c;
        c.snrDb = 30;
        std::vector<WifiGenFrame> fr = wifiTestSchedule();
        for (int phy : {0, 1}) for (int weak = 0; weak < 2; weak++) {
            WifiGenFrame f = fr[(size_t)weak];
            f.phy = phy; f.ampScale = weak ? 0.1 : 1; f.gapSec = weak ? 0.0005 : 0;   // 20 dB down, no gap before it
            c.frames.push_back(f);
        }
        for (auto& f : fr) c.frames.push_back(f);
        WifiGenerator g(c);
        std::vector<cf32> x((size_t)(0.12 * c.rate));
        g.generate(x.data(), x.size());
        struct Got { uint64_t strong = 0, weak = 0, ofdm = 0, all = 0; };
        auto count = [&](const std::vector<cf32>& in, const std::vector<size_t>& blocks) {
            WifiReceiver r;
            Got q;
            r.configure(c.rate);
            r.setFrameMetaCallback([&](const uint8_t*, size_t, const WifiFrameMeta& m) { if (!m.fcsOk) return; q.all++; q.ofdm += m.ofdm; (m.rssiDbfs < -25 ? q.weak : q.strong)++; });
            for (size_t i = 0, b = 0; i < in.size(); b++) { const size_t k = std::min(in.size() - i, blocks[b % blocks.size()]); r.feed(in.data() + i, k); i += k; }
            return q;
        };
        const Got ref = count(x, {65536});
        printf("  back to back: %llu frames, %llu 20 dB down, %llu OFDM\n", (unsigned long long)ref.all, (unsigned long long)ref.weak, (unsigned long long)ref.ofdm);
        CHECK(ref.weak >= 13 && ref.ofdm >= 13, "weak after strong: %llu weak, %llu OFDM", (unsigned long long)ref.weak, (unsigned long long)ref.ofdm);
        for (const std::vector<size_t>& b : {std::vector<size_t>{1}, {1, 7, 63, 64, 65, 1023, 5000, 3}, {511, 513}, {4097}}) {
            const Got q = count(x, b);
            CHECK(q.all == ref.all && q.weak == ref.weak && q.ofdm == ref.ofdm, "blocks from %zu: %llu frames, not %llu", b[0], (unsigned long long)q.all, (unsigned long long)ref.all);
        }
        {   // a steady carrier over the frames (the radio's own, at the centre): it repeats after 16 samples too, and the search has to get past it
            WifiGenConfig d;
            d.snrDb = 30;
            d.frames = {fr[0]};
            d.frames[0].phy = 1; d.frames[0].gapSec = 0.001;
            WifiGenerator gd(d);
            std::vector<cf32> y((size_t)(0.4 * d.rate));
            gd.generate(y.data(), y.size());
            const Got plain = count(y, {65536});
            float top = 0;
            for (const cf32& v : y) top = std::max(top, std::abs(v));
            for (cf32& v : y) v += 0.06f * top;
            const Got want = count(y, {65536});
            printf("  under a carrier: %llu OFDM frames of %llu\n", (unsigned long long)want.ofdm, (unsigned long long)plain.ofdm);
            CHECK(plain.ofdm > 50 && want.ofdm + 2 >= plain.ofdm, "under a carrier: %llu OFDM frames of %llu", (unsigned long long)want.ofdm, (unsigned long long)plain.ofdm);
            for (size_t b : {(size_t)1, (size_t)509, (size_t)4096}) {
                const Got q = count(y, {b});
                CHECK(q.ofdm == want.ofdm, "under a carrier, blocks of %zu: %llu OFDM frames, not %llu", b, (unsigned long long)q.ofdm, (unsigned long long)want.ofdm);
            }
        }
        const float bad[] = {NAN, INFINITY, -INFINITY, 1e38f, -3e38f, 1e19f, 1e10f};
        for (float v : bad) {
            std::vector<cf32> y = x;
            for (size_t i = 0; i < 2000; i++) y[i * 97 % 20000] = cf32(v, i & 1 ? v : 0.f);   // in the first millisecond
            const Got q = count(y, {65536});
            CHECK(q.all + 2 >= ref.all && q.ofdm + 1 >= ref.ofdm, "after samples of %g: %llu frames (%llu OFDM), not %llu", (double)v, (unsigned long long)q.all, (unsigned long long)q.ofdm, (unsigned long long)ref.all);
        }
    }
    {   // too slow a rate: not ready, no crash
        WifiReceiver r;
        r.configure(10e6);
        std::vector<cf32> buf(10000, cf32(0.1f, 0));
        r.feed(buf.data(), buf.size());
        CHECK(!r.ready(), "10 Msps ready");
    }
    printf("  %.1f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    printf(fails ? "wifi rx: %d FAILED\n" : "wifi rx: all passed\n", fails);
    return fails ? 1 : 0;
}
