// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared native-source lifecycle: a rejected rate must never restart partially configured hardware.
#include "../../core/src/source/native_common.h"
#include <iostream>
using namespace dect2;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::cerr << "FAIL line " << __LINE__ << ": " #c << '\n'; ++failures; } } while (0)

class RefusingSource final : public native::NativeSource {
public:
    bool selected = false, refuseRate = false;
    int releases = 0;
    std::atomic<int> streams{0};
    ~RefusingSource() override { stop(); }
    bool running() const { return run_.load(); }
protected:
    bool openDevice(const TuneSettings& s, std::string& err) override { selected = true; return configure(s, err, false); }
    bool configure(const TuneSettings& s, std::string& err, bool) override {
        requested_ = rate_ = s.sampleRate;   // emulate a vendor call that fails after changing some settings
        if (refuseRate) { err = "vendor refused the new rate"; return false; }
        return true;
    }
    void closeDevice() override { if (selected) { selected = false; ++releases; } }
    void streamLoop() override {
        ++streams;
        while (run_) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
};

// A network radio that does not open: the message is all the shared part knows, the driver said "try again"
class AbsentSource final : public native::NativeSource {
public:
    std::string message;   // empty: the radio opens
    std::atomic<int> opens{0};
    ~AbsentSource() override { stop(); }
protected:
    bool openDevice(const TuneSettings&, std::string& err) override { ++opens; err = message; openFailure_ = OpenFailure::Retry; return message.empty(); }
    bool configure(const TuneSettings&, std::string&, bool) override { return true; }
    void closeDevice() override {}
    void streamLoop() override {}
};

static bool awaitStreams(const RefusingSource& s, int count) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (s.streams.load() < count && std::chrono::steady_clock::now() < end)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return s.streams.load() == count;
}

int main() {
    RefusingSource source;
    IqRing ring(1024);
    TuneSettings t; t.sampleRate = 2e6;
    std::string err;
    CHECK(source.start(t, ring, err));
    CHECK(awaitStreams(source, 1));
    source.refuseRate = true;
    t.sampleRate = 4e6;
    CHECK(!source.retune(t, err));
    CHECK(err == "vendor refused the new rate");
    CHECK(!source.running() && !source.selected && source.releases == 1);
    source.stop();
    CHECK(source.streams.load() == 1);   // no stream may observe the rejected configuration
    CHECK(source.releases == 1);

    // A failure must not prevent a fresh selection, or a subsequent successful rate restart.
    source.refuseRate = false;
    CHECK(source.start(t, ring, err));
    CHECK(awaitStreams(source, 2));
    t.sampleRate = 8e6;
    CHECK(source.retune(t, err));
    CHECK(awaitStreams(source, 3));
    CHECK(source.selected && source.running() && source.sampleRate() == 8e6);
    source.stop(); source.stop();
    CHECK(!source.selected && !source.running() && source.releases == 2);

    // #1036: an address that gave no answer within the whole wait is asked once; one that refused at once is tried again
    {
        AbsentSource off, busy;
        off.message = "rtl_tcp: no answer from 192.0.2.1:1234 within 8 s (wrong address, or the radio is off)";
        busy.message = "rtl_tcp: 192.0.2.1:1234 refused the connection";
        CHECK(!off.start(t, ring, err) && off.opens == 1 && err == off.message);
        CHECK(!busy.start(t, ring, err) && busy.opens > 1);
    }
    // and a network address is never the radio the program moves to by itself
    {
        DeviceInfo usb, net, stream;
        usb.kind = net.kind = stream.kind = DeviceInfo::Native;
        usb.board = "rtlsdr"; usb.name = "RTL-SDR";
        net.board = "rtltcp"; net.name = "rtl_tcp 192.0.2.1:1234 (network)";
        stream.board = "iqstream"; stream.name = "IQ stream";
        CHECK(usb.autoPickable() && !net.autoPickable() && !stream.autoPickable());
    }
    // #746: a radio that opens but whose stream dies at once is not opened many times a second (each open clicks a Perseus's relays), and a
    // stop during the longer wait does not wait it out
    {
        AbsentSource dead;   // no message: it opens, and its stream ends at once
        CHECK(dead.start(t, ring, err));
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));
        CHECK(dead.opens >= 3 && dead.opens <= 5);
        const auto t0 = std::chrono::steady_clock::now();
        dead.stop();
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(900));
        using N = native::NativeSource;
        CHECK(N::reopenDelayMs(0) == 0 && N::reopenDelayMs(2) == 0 && N::reopenDelayMs(3) == 1000 && N::reopenDelayMs(7) == 16000 && N::reopenDelayMs(1000) == 30000);
    }
    std::cout << "native lifecycle: " << failures << " failure(s)\n";
    return failures ? 1 : 0;
}
