// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Quansheng UV-K1 / UV-K5 V3 as a level scanner over USB (Mr.AjTy, Discord). The radio runs the KScope app on the F4HWN firmware and sweeps
// by itself: it reports one signal level per channel, not I/Q samples, so this is a spectrum of levels and nothing is decoded from it.
// Protocol: the serial frames of KScope (dobrishinov/uvk1-kscope, Apache-2.0, docs/PROTOCOL.md; facts of the protocol only, no code taken,
// see THIRD_PARTY.md): 38400 baud, frame AB CD type len payload sum (sum: 8-bit sum of type, len and payload), frequencies in 10 Hz,
// a level byte is dBm + 160 (0: not measured).
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <atomic>
#include <vector>

namespace dect2 {
namespace esp32 { class SerialPort; }
namespace kscope {

constexpr int kBaud = 38400;
constexpr size_t kMaxPayload = 72;
enum Type : uint8_t {
    Hello = 0x01, Range = 0x02, Listen = 0x08, Resume = 0x09, Alive = 0x0E, Stop = 0x12,
    Points = 0x82,   // radio to computer: levels of the sweep
};
enum Wait : uint8_t { Fast = 0, Normal = 1, Precise = 5 };

std::vector<uint8_t> frame(uint8_t type, const std::vector<uint8_t>& payload);
std::vector<uint8_t> helloFrame();
std::vector<uint8_t> aliveFrame();
std::vector<uint8_t> stopFrame();
// a sweep of `count` channels from firstHz, stepHz apart (8333 Hz: the 25/3 kHz air band raster)
std::vector<uint8_t> rangeFrame(double firstHz, double stepHz, int count, Wait wait);
std::vector<uint8_t> listenFrame(double hz, bool am);
// the frequency of channel k of a sweep, as the radio computes it (the 8.33 kHz step is exact thirds of 25 kHz)
double channelHz(double firstHz, double stepHz, int k);

// Byte stream to frames. Bytes that are not a frame (the radio's in-band audio, noise at connect) are skipped: a frame is only taken when
// its sum checks.
class Parser {
public:
    void feed(const uint8_t* p, size_t n);
    bool next(uint8_t& type, std::vector<uint8_t>& payload);   // the next whole frame, oldest first
    uint64_t dropped() const { return dropped_; }
private:
    std::vector<uint8_t> buf_;
    uint64_t dropped_ = 0;
};

struct PointsMsg {
    bool list = false, last = false;
    int first = 0;                 // index of the first level in the sweep
    std::vector<float> dbm;        // NaN: not measured
};
bool parsePoints(const std::vector<uint8_t>& payload, PointsMsg& out);

// The radio over a serial port: a reader thread, the sweep it was asked for and the newest level of each channel.
struct Sweep { double firstHz = 0, stepHz = 0; std::vector<float> dbm; uint64_t sweeps = 0; };
class Scope {
public:
    ~Scope();
    bool open(const std::string& port, std::string& err);
    bool open(std::unique_ptr<esp32::SerialPort> port);   // tests: an in-memory port
    void close();
    bool connected() const { return run_.load(); }
    bool setRange(double startHz, double stopHz, double stepHz, Wait wait);
    bool listen(double hz, bool am);
    bool stop();
    Sweep sweep() const;
    std::string portName() const;
private:
    void reader();
    bool send(const std::vector<uint8_t>& f);
    std::unique_ptr<esp32::SerialPort> port_;
    std::thread th_;
    std::atomic<bool> run_{false};
    mutable std::mutex mu_;
    std::mutex wmu_;
    Sweep sw_;
    double lastAlive_ = 0;
};

}  // namespace kscope
}  // namespace dect2
