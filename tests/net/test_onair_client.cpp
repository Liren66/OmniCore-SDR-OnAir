// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OnAir SDR as a client of onair-server (dect2/net/onair_client.h): the pure parts, then the client against the real remote-control
// server (RemoteApiServer) with a fake host on a free loopback port: the token, the spectrum, and every command arriving.
#include "dect2/net/onair_client.h"
#include "dect2/results/web_import.h"
#include "dect2/results/web_schema.h"
#include "dect2/t2/t2rx.h"
#include "dect2/net/remote_api.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

// The server's spectrum frame, laid out as ServerHost::spectrumBinaryZoom writes it
static std::string specFrame(uint32_t seq, float centre, float rate, float lo, float hi, const std::vector<unsigned char>& bins) {
    std::string f(1, '\x01');
    auto put32 = [&](uint32_t x) { for (int i = 0; i < 4; i++) f.push_back((char)((x >> (8 * i)) & 0xFF)); };
    auto putF = [&](float v) { uint32_t x; std::memcpy(&x, &v, 4); put32(x); };
    put32(seq); putF(centre); putF(rate); putF(lo); putF(hi);
    for (unsigned char b : bins) f.push_back((char)b);
    return f;
}

struct FakeHost : RemoteApiHost {
    std::mutex mu;
    int family = 7, modeCalls = 0;
    std::string sub;
    double freq = 100e6, gain = 0, rate = 0;
    bool running = false;
    uint64_t specSeq = 0;
    std::string remotePanelJson(uint64_t& seq) override {   // an ADS-B report, as webschema::panelJsonFull writes it
        dect2::RxTelemetry t;
        t.standard = 12;
        t.adsb.aircraft.resize(1);
        t.adsb.aircraft[0].icao = 0x4CA123;
        t.adsb.aircraft[0].callsign = "RYR12AB";
        std::string j;
        dect2::webschema::panelJsonFull(t, j);
        seq = 7;
        return j;
    }
    std::string statusJson() override {
        std::lock_guard<std::mutex> lk(mu);
        char b[400];
        snprintf(b, sizeof b, "{\"running\":%s,\"wanted\":true,\"deviceIndex\":0,\"device\":\"Test signal\",\"deviceKind\":\"synthetic\",\"family\":%d,\"mode\":\"m\",\"modeId\":\"m\",\"sub\":%s,"
                 "\"demod\":\"auto\",\"error\":\"\",\"frequencyHz\":%.0f,\"sampleRateHz\":%.0f,\"gainDb\":%.1f}",
                 running ? "true" : "false", family, sub.empty() ? "null" : ("\"" + sub + "\"").c_str(), freq, rate > 0 ? rate : 2e6, gain);
        return b;
    }
    std::string devicesJson() override { return "[]"; }
    std::string modesJson() override { return "[]"; }
    std::string telemetryJson(uint64_t& seq) override { seq = 1; return "{}"; }
    std::string spectrumJson(int, uint64_t& seq) override { seq = 1; return "{}"; }
    bool start(int, std::string&) override { std::lock_guard<std::mutex> lk(mu); running = true; return true; }
    bool stop(std::string&) override { std::lock_guard<std::mutex> lk(mu); running = false; return true; }
    bool setMode(int f, const std::string& s, std::string&) override { std::lock_guard<std::mutex> lk(mu); family = f; sub = s; modeCalls++; return true; }
    bool setFrequencyHz(double hz, std::string&) override { std::lock_guard<std::mutex> lk(mu); freq = hz; return true; }
    bool setSampleRateHz(double hz, std::string&) override { std::lock_guard<std::mutex> lk(mu); rate = hz; return true; }
    bool setGainDb(double db, std::string&) override { std::lock_guard<std::mutex> lk(mu); gain = db; return true; }
    bool spectrumBinary(int bins, uint64_t& seq, std::string& frame) override {
        std::lock_guard<std::mutex> lk(mu);
        seq = ++specSeq;   // a new frame each time it is asked
        std::vector<unsigned char> v((size_t)std::min(bins, 64));
        for (size_t i = 0; i < v.size(); i++) v[i] = (unsigned char)(i * 4);
        frame = specFrame((uint32_t)seq, (float)freq, 2e6f, -120.f, 0.f, v);
        return true;
    }
};

template <class F> static bool waitFor(F f, int ms = 6000) {
    for (int i = 0; i < ms / 20; i++) { if (f()) return true; std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
    return f();
}

int main() {
    // ---- the spectrum frame
    {
        const std::string f = specFrame(7, 433.92e6f, 2.4e6f, -120.f, 0.f, {0, 255, 51});
        onairc::SpecFrame s;
        CHECK(onairc::parseSpectrum((const unsigned char*)f.data(), f.size(), s));
        CHECK(s.seq == 7 && std::fabs(s.centreHz - 433.92e6) < 64 && s.rateHz == 2.4e6 && s.dbfs.size() == 3);
        CHECK(std::fabs(s.dbfs[0] + 120.f) < 1e-3f && std::fabs(s.dbfs[1]) < 1e-3f && std::fabs(s.dbfs[2] + 96.f) < 1e-3f);
        CHECK(!onairc::parseSpectrum((const unsigned char*)f.data(), 20, s));                       // too short
        const std::string bad = specFrame(1, 1e6f, 0.f, -120.f, 0.f, {1});
        CHECK(!onairc::parseSpectrum((const unsigned char*)bad.data(), bad.size(), s));             // no rate
        std::string audio = f; audio[0] = 0x02;
        CHECK(!onairc::parseSpectrum((const unsigned char*)audio.data(), audio.size(), s));         // not a spectrum
    }
    // ---- the status
    {
        onairc::Status st;
        CHECK(onairc::parseStatus("{\"running\":true,\"family\":41,\"sub\":\"ft8\",\"mode\":\"HF digital\",\"frequencyHz\":14074000,\"sampleRateHz\":250000,\"gainDb\":12.5,\"error\":\"\"}", st));
        CHECK(st.valid && st.running && st.family == 41 && st.sub == "ft8" && st.freqHz == 14074000 && st.rateHz == 250000 && st.gainDb == 12.5);
        CHECK(onairc::parseStatus("{\"running\":false,\"family\":7,\"sub\":null}", st) && !st.running && st.sub.empty());
        onairc::Status keep = st;
        CHECK(!onairc::parseStatus("{\"error\":\"token required\"}", st) && st.family == keep.family);   // not a status: the old one stays
    }
    // ---- the sound: 16 kHz mono to 48 kHz stereo, three output samples each, continuous over a block boundary
    {
        std::vector<float> out;
        float prev = 0; double ph = 0;
        const int16_t in[4] = {0, 16384, 16384, -16384};
        unsigned char pcm[8];
        for (int i = 0; i < 4; i++) { pcm[2 * i] = (unsigned char)(in[i] & 0xFF); pcm[2 * i + 1] = (unsigned char)((uint16_t)in[i] >> 8); }
        onairc::pcmToStereo48k(pcm, 4, 16000, out, prev, ph);        // two samples
        std::vector<float> all = out;
        onairc::pcmToStereo48k(pcm + 4, 4, 16000, out, prev, ph);    // the next two
        all.insert(all.end(), out.begin(), out.end());
        CHECK(all.size() == 4 * 3 * 2);
        for (size_t i = 0; i + 1 < all.size(); i += 2) CHECK(all[i] == all[i + 1]);   // both channels
        CHECK(std::fabs(all[2 * 4] - 0.5f / 3) < 1e-4f);    // between 0 and 0.5, a third of the way (second input sample's first output)
        CHECK(std::fabs(all[2 * 9] - 0.5f) < 1e-4f);        // the fourth input sample's first output still starts at 0.5
        CHECK(std::fabs(all.back() - (0.5f - 1.0f * 2 / 3)) < 1e-4f);
    }
    // ---- the address, the path, the subscription
    {
        std::string h; int p = 0;
        CHECK(onairc::splitAddress("http://192.168.1.20:8765/?token=abc", h, p) && h == "192.168.1.20" && p == 8765);
        CHECK(onairc::splitAddress("pi5.local", h, p) && h == "pi5.local" && p == 0);
        CHECK(onairc::splitAddress("[fe80::1]:9000", h, p) && h == "fe80::1" && p == 9000);
        CHECK(onairc::splitAddress("fe80::1", h, p) && h == "fe80::1" && p == 0);
        CHECK(!onairc::splitAddress("", h, p));
        CHECK(onairc::wsPath() == "/api/v1/ws");
        const std::string sj = onairc::subscribeJson(true);
        CHECK(sj.find("\"spectrum\":true") != std::string::npos && sj.find("\"fmt\":\"u8\"") != std::string::npos && sj.find("\"audio\":true") != std::string::npos);
    }
    // ---- against the real remote-control server
    {
        FakeHost host;
        RemoteApiServer srv(host);
        RemoteApiConfig c;
        c.on = true; c.port = 0; c.token = "0123456789abcdef+to/ken"; c.requireTokenLocal = true;   // characters a query would mangle
        CHECK(srv.configure(c) && srv.status().listening);
        const int port = srv.config().port;

        std::string err;
        CHECK(!onairServerProbe("127.0.0.1", port, "wrong-token-wrong-token", 3000, err));
        CHECK(err.find("token") != std::string::npos);
        CHECK(onairServerProbe("127.0.0.1", port, c.token, 3000, err));

        OnAirClient bad("127.0.0.1", port, "");
        CHECK(!bad.start(err) && err.find("token") != std::string::npos);

        OnAirClient cl("127.0.0.1", port, c.token);
        cl.setAudio(false, 1.0f);   // no sound device in a test
        CHECK(cl.start(err));
        CHECK(waitFor([&] { return cl.connected(); }));
        SpectrumFrame f;
        double centre = 0, rate = 0;
        CHECK(waitFor([&] { return cl.latestSpectrum(f, 0, centre, rate); }));
        CHECK(f.dbfs.size() == 64 && rate == 2e6 && std::fabs(centre - 100e6) < 64);
        CHECK(f.dbfs.size() == 64 && std::fabs(f.dbfs[1] - (-120.f + 4 * 120.f / 255.f)) < 1e-3f);
        const uint64_t s1 = f.seq;
        CHECK(waitFor([&] { return cl.latestSpectrum(f, s1, centre, rate); }));   // it keeps coming
        {   // the mode's results: the panel comes once per new report, and reads back into this app's own telemetry
            std::string pj;
            uint64_t ps = 0;
            CHECK(waitFor([&] { return cl.latestPanel(pj, 0, ps); }));
            CHECK(!cl.latestPanel(pj, ps, ps));   // the server's seq did not change: nothing new
            dect2::RxTelemetry rx;
            CHECK(dect2::webimport::panelImport(pj, rx));
            CHECK(rx.standard == 12 && rx.adsb.aircraft.size() == 1 && rx.adsb.aircraft[0].icao == 0x4CA123u && rx.adsb.aircraft[0].callsign == "RYR12AB");
        }

        cl.setMode(43, "ft8");
        cl.setFrequency(14074000);
        cl.setGain(20);
        cl.setSampleRate(250000);
        cl.run(true);
        CHECK(waitFor([&] { std::lock_guard<std::mutex> lk(host.mu); return host.running && host.freq == 14074000 && host.gain == 20 && host.rate == 250000 && host.family == 43 && host.sub == "ft8"; }));
        CHECK(waitFor([&] { const onairc::Status s = cl.status(); return s.valid && s.running && s.family == 43 && s.sub == "ft8" && s.freqHz == 14074000; }));
        CHECK(waitFor([&] { return cl.latestSpectrum(f, 0, centre, rate) && std::fabs(centre - 14074000) < 2; }));   // the spectrum follows the server
        cl.setFrequency(7074000);
        cl.setFrequency(7047500);   // the newest value of each is what goes
        CHECK(waitFor([&] { std::lock_guard<std::mutex> lk(host.mu); return host.freq == 7047500; }));
        CHECK(cl.kbitPerSec() >= 0);

        cl.stop();
        CHECK(!cl.connected());
        srv.configure(RemoteApiConfig());
    }
    // ---- nothing listening: a clear error, quickly
    {
        std::string err;
        OnAirClient none("127.0.0.1", 1, "");
        const auto t0 = std::chrono::steady_clock::now();
        CHECK(!none.start(err) && !err.empty());
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(6));
    }
    if (failures) { printf("%d failure(s)\n", failures); return 1; }
    printf("onair_client: ok\n");
    return 0;
}
