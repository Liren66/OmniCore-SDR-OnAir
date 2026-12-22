// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The spectrum analyser's stepped sweep (any radio but the HackRF) through the engine, with a fake live radio: samples come in real time
// whatever the receiver does, a retune takes 25 ms like a USRP B210's through UHD, and one carrier sits at 100.3 MHz. A step needs only a
// few ms of signal, so the radio delivers far more than the sweep uses: the samples of one step must come from that step's frequency, and
// the time the receiver spends waiting for the retune is not CPU load.
#include "dect2/specan/specan_rx.h"
#include "dect2/specan/specan_dsp.h"
#include "dect2/engine/engine.h"
#include "dect2/source/source.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {
constexpr double kRate = 10e6, kToneHz = 100.3e6;
constexpr int kRetuneMs = 25;

class SweptRadio : public IqSource {
public:
    bool start(const TuneSettings& s, IqRing& ring, std::string&) override {
        centre_ = s.centerHz;
        run_ = true;
        th_ = std::thread([this, &ring] { loop(ring); });
        return true;
    }
    void stop() override { run_ = false; if (th_.joinable()) th_.join(); }
    bool retune(const TuneSettings& s, std::string&) override {
        const auto a = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(kRetuneMs));   // UHD's set_rx_freq on a B210
        retuneMs_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
        centre_ = s.centerHz;
        afterRetune_ = true;
        retunes_++;
        return true;
    }
    double sampleRate() const override { return kRate; }
    bool realtimeHardware() const override { return true; }
    ~SweptRadio() override { stop(); }
    int retunes() const { return retunes_; }
    // what a retune really took, with the radio's late first block after it: a sleep of 25 ms lasts 25 to 150 ms on a busy shared CI Mac, and
    // its sample thread oversleeps by up to 30 ms. That is the radio's time, not the engine's
    double retuneMs() const { return retunes_ ? (retuneMs_.load() + lateMs_.load()) / retunes_ : (double)kRetuneMs; }private:
    void loop(IqRing& ring) {
        const size_t n = 50000;   // 5 ms a block
        std::vector<cf32> b(n);
        uint32_t seed = 1;
        double ph = 0;
        auto next = std::chrono::steady_clock::now();
        while (run_) {
            const double off = kToneHz - centre_.load();
            const bool in = std::fabs(off) < kRate * 0.45;
            const double w = 2 * M_PI * off / kRate;
            for (size_t i = 0; i < n; i++) {
                seed = seed * 1664525u + 1013904223u;
                const float a = ((seed >> 9) & 0xffff) / 65536.f - 0.5f, c = ((seed >> 3) & 0xffff) / 65536.f - 0.5f;
                cf32 v(a * 0.002f, c * 0.002f);   // noise near -60 dBFS
                if (in) { v += cf32((float)(0.3 * std::cos(ph)), (float)(0.3 * std::sin(ph))); ph += w; }
                b[i] = v;
            }
            ph = std::fmod(ph, 2 * M_PI);
            ring.write(b.data(), n);
            // the radio's own delay: how far behind its schedule the first block after a retune came (its thread overslept)
            if (afterRetune_.exchange(false)) lateMs_ += std::max(0.0, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - next).count());
            next += std::chrono::microseconds((int64_t)(1e6 * n / kRate));
            std::this_thread::sleep_until(next);
        }
    }
    std::atomic<double> centre_{0};
    std::atomic<bool> run_{false};
    std::atomic<int> retunes_{0};
    std::atomic<double> retuneMs_{0}, lateMs_{0};
    std::atomic<bool> afterRetune_{false};
    std::thread th_;
};
SweptRadio* gRadio = nullptr;
}

int main() {
    setTestSourceFactory([](const DeviceInfo&) { auto* r = new SweptRadio(); gRadio = r; return std::unique_ptr<IqSource>(r); });
    Engine e;
    DeviceInfo dev; dev.kind = DeviceInfo::Native; dev.board = "usrp"; dev.name = "USRP B210 (fake)";
    TuneSettings t;
    t.centerHz = 100e6; t.sampleRate = kRate; t.rateChosen = true; t.bandwidthMhz = 8;
    FileOptions fo;
    e.setStandard(44);
    e.specan().setRange(60e6, 140e6);   // 11 steps of 7.5 MHz
    e.specan().setBinHz(50e3);
    CHECK(e.start(dev, t, fo), "engine start");
    RxTelemetry rx;
    uint64_t seq = 0;
    float load = 0, cpu = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 8.0) {
        if (e.latestRx(rx, seq)) seq = rx.seq;
        const SampleLoss l = e.sampleLoss();
        load = l.loadPct; cpu = l.cpuPct;
        if (rx.specan.blocksOk >= 12 && std::chrono::steady_clock::now() - t0 > std::chrono::seconds(4)) break;   // the load is measured over two seconds
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    const SpecanTelemetry& s = rx.specan;
    const SampleLoss l = e.sampleLoss();
    printf("  %s; %d steps, %d retunes; load %.0f %%, CPU %.0f %%, CPU loss %.2f s\n", specanSummary(s).c_str(), s.steps, gRadio ? gRadio->retunes() : -1,
           load, cpu, l.cpuSec);
    CHECK(s.blocksOk >= 3 && !s.native && s.steps >= 10, "stepped sweeps: %llu, %d steps", (unsigned long long)s.blocksOk, s.steps);
    // a step costs the retune and a few ms of signal, not a wait for the engine's next telemetry tick (33 ms): the engine's part stays within 25 ms
    const double retune = std::max<double>(kRetuneMs, gRadio ? gRadio->retuneMs() : kRetuneMs);
    printf("  a retune and the radio's first block after it took %.1f ms on this machine\n", retune);
    CHECK(s.sweepMs < s.steps * (retune + 25.0), "a sweep of %d steps took %.0f ms (the radio's retunes %.1f ms each)", s.steps, s.sweepMs, retune);
    // the carrier where it is: a step's samples come from that step's frequency, not from a step before it
    CHECK(std::fabs(s.peakHz - kToneHz) < 0.2e6, "the peak at %.3f MHz (the carrier is at %.3f MHz)", s.peakHz / 1e6, kToneHz / 1e6);
    if (!s.live.empty()) {
        const SaGrid g = saMakeGrid(s.loHz, s.loHz + s.binHz * s.live.size(), s.binHz);
        float away = -200;
        for (double f = 62e6; f < 138e6; f += 0.25e6) if (std::fabs(f - kToneHz) > 2e6) away = std::max(away, s.live[(size_t)g.index(f)]);
        CHECK(away < s.levelDb - 30, "no copy of the carrier elsewhere in the sweep: strongest bin away from it %.1f dBFS, carrier %.1f dBFS", away, s.levelDb);
    }
    // waiting for the radio's retune is not work: the receiver's load stays well under real time, and the samples the sweep does not use
    // are not lost to a slow computer
    CHECK(load < 80, "the reported load %.0f %% (the receiver only waits for the retunes)", load);
    CHECK(l.cpuSec < 0.1, "%.2f s of signal counted as lost to the CPU", l.cpuSec);
    e.stop();
    setTestSourceFactory(nullptr);
    printf(fails ? "specan stepped: %d FAILED\n" : "specan stepped: all passed\n", fails);
    return fails ? 1 : 0;
}
