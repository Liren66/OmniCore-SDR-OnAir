// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Aaronia SPECTRAN V6 / V6 ECO driver (source_spectran.cpp) against the fake RTSA API (spectran_fake.cpp): listing, the IQ receiver and
// raw modes, the sample-rate plan, the reference level and the sample scale, live retunes, rate changes (the device stopped first), an
// unplug and reopen, a busy device, the transmitter's timed packets and its end, and the three entries of a V6 ECO (RX, TX, RX+TX: the
// transmitter sending through the device its receiver has open). Never touches a real device.
// Only simulated: the fake follows Aaronia's public documentation and, with "eco_real" set, what was measured on a V6 ECO
// (docs/SPECTRAN-V6.md): the last block checks what the driver does for that device.
#include "../../core/src/source/native_common.h"
#include <filesystem>
#include "dect2/source/autogain.h"
#include "dect2/source/spectran_sweep.h"
#include <iostream>
using namespace dect2;
namespace ag = dect2::ag;

namespace dect2 { namespace native {
void listSpectran(std::vector<DeviceInfo>& out);
std::unique_ptr<IqSource> makeSpectran(const DeviceInfo& d);
std::unique_ptr<TxSink> makeSpectranTx(const DeviceInfo& d);
double spectranRawRateForTest(double want, bool eco, int* clockIdx, int* decimLog2);
} }

static int failures = 0;
static constexpr double kPi = 3.14159265358979323846;
#define CHECK(c) do { if (!(c)) { std::cerr << "FAIL line " << __LINE__ << ": " #c << '\n'; ++failures; } } while (0)

static double (*num)(const char*) = nullptr;
static void (*setv)(const char*, double) = nullptr;
static const char* (*str)(const char*) = nullptr;

static bool approx(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// waits for fresh samples (the ring emptied first, then 150 ms), returns the mean magnitude and the mean phase step of the last 4096
static bool tone(IqRing& ring, double& mag, double& step) {
    std::vector<cf32> b(1 << 20);
    while (ring.read(b.data(), b.size())) {}
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    size_t got = 0;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (got < 8192 && std::chrono::steady_clock::now() < end) {
        got += ring.read(b.data() + got, b.size() - got);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (got < 8192) return false;
    const cf32* x = b.data() + got - 4096;
    double m = 0; std::complex<double> s = 0;
    for (int k = 0; k < 4096; k++) {
        m += std::abs(x[k]);
        if (k) s += std::complex<double>(x[k]) * std::conj(std::complex<double>(x[k - 1]));
    }
    mag = m / 4096;
    step = std::arg(s);
    return true;
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path() / ("onair-spectran-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(dir);
#ifdef _WIN32
    const auto file = dir / "AaroniaRTSAAPI.dll";
    _putenv_s("DECT2_NATIVE_LIBDIR", dir.string().c_str());
#elif defined(__APPLE__)
    const auto file = dir / "libAaroniaRTSAAPI.dylib";
    setenv("DECT2_NATIVE_LIBDIR", dir.string().c_str(), 1);
#else
    const auto file = dir / "libAaroniaRTSAAPI.so";
    setenv("DECT2_NATIVE_LIBDIR", dir.string().c_str(), 1);
#endif
    fs::copy_file(argv[1], file);
    native::DynLib fake;
    if (!fake.open({file.string()}) || !fake.get(num, "fake_spectran_num") || !fake.get(setv, "fake_spectran_set") || !fake.get(str, "fake_spectran_str")) return 2;
    setv("v6count", 1);
    setv("ecocount", 1);

    // ---- the rate plan of the raw mode
    int c = -2, k = -2;
    CHECK(native::spectranRawRateForTest(2e6, true, &c, &k) == 3.84e6 && c == -1 && k == 4);          // 61.44 / 16
    CHECK(native::spectranRawRateForTest(61.44e6, true, &c, &k) == 61.44e6 && k == 0);
    CHECK(native::spectranRawRateForTest(100e6, true, &c, &k) == 61.44e6);                               // the fastest there is
    CHECK(native::spectranRawRateForTest(2e6, false, &c, &k) == 2.4e6 && c == 2 && k == 5);              // 76.8 / 32
    CHECK(native::spectranRawRateForTest(23e6, false, &c, &k) == 23.04e6 && c == 0 && k == 1);           // 46.08 / 2 (= 92.16 / 4 of Aaronia's README: the slower clock)
    CHECK(native::spectranRawRateForTest(46.08e6, false, &c, &k) == 46.08e6 && c == 0 && k == 0);        // equal rates: the slower clock
    CHECK(native::spectranRawRateForTest(1e9, false, &c, &k) == 245.76e6 && c == 6 && k == 0);
    CHECK(native::spectranRawRateForTest(1e3, false, &c, &k) == 46.08e6 / 512);

    // ---- the list
    std::vector<DeviceInfo> devs;
    native::listSpectran(devs);
    CHECK(devs.size() == 4);   // the V6, and the V6 ECO three times: RX, TX, RX+TX
    if (devs.size() != 4) { std::cerr << "no devices\n"; return 1; }
    CHECK(num("init_with_path") == 1 && num("init") == 0 && num("memory") == 1 && num("rescan") >= 1);
    CHECK(fs::path(str("initpath")) == dir);
    const DeviceInfo& v6 = devs[0];
    const DeviceInfo& eco = devs[1];
    const DeviceInfo& ecoTx = devs[2];
    const DeviceInfo& ecoTrx = devs[3];
    CHECK(v6.board == "spectran" && v6.nativeArgs == "spectranv6|V6-1000" && v6.serial == "V6-1000");
    CHECK(eco.nativeArgs == "spectranv6eco|ECO-1000" && eco.name.find("V6 ECO") != std::string::npos);
    CHECK(v6.maxRateHz == 245.76e6 && eco.maxRateHz == 61.44e6 && v6.canTransmit && v6.canReceive && !v6.txFullDuplex);
    // the V6 ECO: RX never transmits, TX never receives, RX+TX does both at once; one device (one serial: one claim)
    CHECK(eco.canReceive && !eco.canTransmit && !eco.txFullDuplex && eco.name.find(" RX (") != std::string::npos);
    CHECK(!ecoTx.canReceive && ecoTx.canTransmit && !ecoTx.txFullDuplex && ecoTx.nativeArgs == "spectranv6eco|ECO-1000|tx" && ecoTx.name.find(" TX (") != std::string::npos);
    CHECK(ecoTrx.canReceive && ecoTrx.canTransmit && ecoTrx.txFullDuplex && ecoTrx.nativeArgs == "spectranv6eco|ECO-1000|trx" && ecoTrx.name.find(" RX+TX (") != std::string::npos);
    CHECK(eco.serial == ecoTx.serial && eco.serial == ecoTrx.serial && ecoTrx.minFreqHz == 14e6 && ecoTx.minFreqHz == 22e6);
    CHECK(native::makeSpectranTx(eco) == nullptr && native::makeSpectran(ecoTx) == nullptr);
    auto hasKey = [](const DeviceInfo& d, const char* key) { for (const auto& s : d.settings) if (s.key == key) return true; return false; };
    CHECK(hasKey(v6, "clock") && hasKey(v6, "rxchan") && !hasKey(eco, "clock") && !hasKey(eco, "rxchan") && hasKey(eco, "preamp") && hasKey(eco, "mode"));
    CHECK(hasKey(eco, "dcfix") && hasKey(ecoTrx, "dcfix") && !hasKey(ecoTx, "dcfix") && !hasKey(v6, "dcfix"));   // the ECO's fast DC offset correction: receiving entries only
    CHECK(hasKey(ecoTrx, "txidle") && !hasKey(ecoTrx, "mode") && hasKey(ecoTrx, "txlead") && !hasKey(eco, "txidle") && !hasKey(eco, "txlead") && hasKey(v6, "txlead"));
    CHECK(num("bad_cbsize") == 0);

    IqRing ring(1 << 22);
    std::string err;
    TuneSettings t;
    t.centerHz = 433.92e6; t.sampleRate = 2e6; t.gainDb = 30;
    double mag = 0, step = 0;
    {
        // ---- V6, IQ receiver mode
        auto rx = native::makeSpectran(v6);
        CHECK(rx != nullptr);
        CHECK(rx->start(t, ring, err));
        if (!err.empty()) std::cerr << "start: " << err << '\n';
        CHECK(std::string(str("opentype")) == "spectranv6/iqreceiver");
        CHECK(approx(num("cfg:main/spanfreq"), 2e6 / 1.5, 1e-3));
        CHECK(std::string(str("cfg:device/receiverclock")) == "46MHz");
        CHECK(std::string(str("cfg:device/outputformat")) == "iq" && std::string(str("cfg:device/receiverchannel")) == "Rx1");
        CHECK(num("cfg:main/centerfreq") == 433.92e6 && num("cfg:main/reflevel") == -20);
        CHECK(rx->sampleRate() == 2e6);
        CHECK(tone(ring, mag, step));
        CHECK(approx(mag, 0.5, 0.01));                  // half the reference level arrives as 0.5
        CHECK(approx(step, kPi / 4, 1e-3));            // +rate/8: I and Q in their places
        // live: frequency with a correction, the reference level (the scale follows it), the amplifier
        const double starts = num("start");
        t.centerHz = 1296.1e6; t.radio = {{"ppm", "10"}, {"preamp", "Both"}}; t.gainDb = 0;
        CHECK(rx->retune(t, err));
        CHECK(approx(num("cfg:main/centerfreq"), 1296.1e6 / (1 + 10e-6), 1e-3));
        CHECK(num("cfg:main/reflevel") == 10 && std::string(str("cfg:calibration/preamp")) == "Both");
        CHECK(num("start") == starts);                // no restart for those
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
        // the device adjusts a reference level it does not have (V6 fake: -20 at the lowest): the scale follows what it took
        t.gainDb = 60; err.clear();
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/reflevel") == -20);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
        // a new rate: the device is stopped, set up and started again; nothing that sets the rate is sent while it streams
        t.gainDb = 30;
        for (double rate : {20e6, 100e6, 250e3, 300e6}) {
            t.sampleRate = rate; err.clear();
            const double before = num("stop");
            CHECK(rx->retune(t, err));
            CHECK(num("stop") == before + 1);
            const double span = std::min(rate, 245.76e6) / 1.5;
            CHECK(approx(num("cfg:main/spanfreq"), span, 1e-3));
            CHECK(approx(rx->sampleRate(), std::min(rate, 245.76e6), 1e-3));   // what the device delivers (300 Msps: its fastest)
            CHECK(tone(ring, mag, step) && approx(step, kPi / 4, 1e-3));
        }
        CHECK(std::string(str("cfg:device/receiverclock")) == "245MHz");
        CHECK(num("rate_change_while_streaming") == 0);
        // an unplug: the stream breaks, the driver opens the device again and the samples go on
        t.sampleRate = 2e6;
        CHECK(rx->retune(t, err));
        const double opens = num("opendevice");
        setv("fail_after", 5);
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(6);
        while (num("opendevice") == opens && std::chrono::steady_clock::now() < end) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        CHECK(num("failed_stream") == 1 && num("opendevice") == opens + 1);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
        CHECK(std::string(str("opentype")) == "spectranv6/iqreceiver" && approx(num("cfg:main/spanfreq"), 2e6 / 1.5, 1e-3));
        // the receiver has the device: the transmitter cannot have it too, and says why
        auto tx = native::makeSpectranTx(v6);
        TxTune tt; tt.centerHz = 433e6; tt.sampleRate = 1e6;
        err.clear();
        CHECK(!tx->open(tt, err) && err.find("already open") != std::string::npos && num("busy") == 0);   // (refused before the library is asked)
        // a rescan while it is open keeps it listed
        std::vector<DeviceInfo> again;
        native::listSpectran(again);
        CHECK(again.size() == 4);
        rx->stop();
        CHECK(num("close_while_started") == 0 && num("bad_consume") == 0);
    }
    {
        // ---- V6 ECO, raw mode: 61.44 MHz / a power of two; the ECO has no receiver clock to set
        auto rx = native::makeSpectran(eco);
        t = TuneSettings();
        t.centerHz = 98.5e6; t.sampleRate = 2e6; t.gainDb = 50; t.radio = {{"mode", "raw"}};
        ring.clear(); err.clear();
        CHECK(rx->start(t, ring, err));
        CHECK(std::string(str("opentype")) == "spectranv6eco/raw");
        CHECK(std::string(str("cfg:main/decimation")) == "1 / 16");
        CHECK(rx->sampleRate() == 3.84e6);
        CHECK(num("cfg:main/reflevel") == -40);   // -40 dBm: in the ECO fake's range
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01) && approx(step, kPi / 4, 1e-3));
        t.sampleRate = 61.44e6;
        CHECK(rx->retune(t, err));
        CHECK(std::string(str("cfg:main/decimation")) == "Full" && rx->sampleRate() == 61.44e6);
        rx->stop();
    }
    {
        // ---- V6 raw at a clock the device refuses: a clear error
        setv("no245", 1);
        auto rx = native::makeSpectran(v6);
        t = TuneSettings();
        t.centerHz = 2.4e9; t.sampleRate = 245.76e6; t.radio = {{"mode", "raw"}};
        err.clear();
        CHECK(!rx->start(t, ring, err));
        CHECK(err.find("receiverclock") != std::string::npos);
        setv("no245", 0);
        // a device that is not connected: the start says so
        setv("fail_connect", 1);
        t.sampleRate = 2e6; err.clear();
        auto rx2 = native::makeSpectran(v6);
        CHECK(!rx2->start(t, ring, err));
        CHECK(err.find("did not connect") != std::string::npos);
        setv("fail_connect", 0);
    }
    {
        // ---- the gain slider against a device that comes up in an automatic gain control (the reference level is only taken in Manual)
        setv("agc_start", 1);
        auto rx = native::makeSpectran(v6);
        t = TuneSettings();
        t.centerHz = 433.92e6; t.sampleRate = 2e6; t.gainDb = 25;
        err.clear();
        CHECK(rx->start(t, ring, err));
        CHECK(std::string(str("cfg:device/gaincontrol")) == "manual");   // the default writes Manual first
        CHECK(num("cfg:main/reflevel") == -15);
        CHECK(err.find("no effect") == std::string::npos);
        t.gainDb = 5; err.clear();
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/reflevel") == 5);
        rx->stop();
        // the user chose Power: the device keeps its level, and the message says the slider has no effect
        auto rx2 = native::makeSpectran(v6);
        t.radio = {{"agc", "power"}}; t.gainDb = 25; err.clear();
        CHECK(rx2->start(t, ring, err));
        CHECK(err.find("gain slider has no effect") != std::string::npos);
        rx2->stop();
        setv("agc_start", 0);
        // the profile the Auto gain and the UI use: one reference-level stage, the amplifier listed as a note
        const auto prof = ag::radioProfileFor(v6);
        CHECK(prof.id == "spectran" && prof.settableCount() == 1 && prof.stageIndex("sprea") >= 0);
    }
    {
        // ---- transmit on the V6 ECO: timed packets, kept ahead of the device clock, no gaps, 1.0 = 0 dBm, the end flags at close
        auto tx = native::makeSpectranTx(ecoTx);
        TxTune tt;
        tt.centerHz = 145.5e6; tt.offsetHz = 1000; tt.sampleRate = 1e6; tt.gainDb = -10;   // the default lead of the ECO (0.5 s): a 50 ms lead failed on loaded macOS runners with one late packet
        err.clear();
        CHECK(tx->open(tt, err));
        if (!err.empty()) std::cerr << "tx open: " << err << '\n';
        CHECK(std::string(str("opentype")) == "spectranv6eco/iqtransmitter");
        CHECK(num("cfg:main/centerfreq") == 145.501e6 && num("cfg:main/transgain") == -10 && num("cfg:main/spanfreq") == 20e6);   // 1 Msps: the span is not left below 20 MHz
        CHECK(tx->sampleRate() == 1e6);
        std::vector<cf32> x(10000, cf32(1.f, 0.f));
        x[5] = cf32(3.f, 0.f);   // beyond full scale: clipped
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 30; i++) CHECK(tx->write(x.data(), x.size(), err));   // 0.3 s of samples
        const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        CHECK(took > 0.15);                       // paced by the device clock, not taken all at once
        CHECK(num("tx_samples") == 300000);
        std::cerr << "tx counters: gaps " << num("tx_gaps") << " late " << num("tx_late") << " bad_end " << num("tx_bad_end") << " bad_packet " << num("bad_packet") << " took " << took << " s\n";
        CHECK(num("tx_gaps") == 0 && num("tx_late") == 0 && num("tx_bad_end") == 0 && num("bad_packet") == 0);
        CHECK(num("tx_starts") == 1 && num("tx_ends") == 0);
        CHECK(approx(num("tx_peak"), std::sqrt(0.05), 1e-5));
        CHECK(num("tx_startfreq") == 145.501e6 - 0.5e6 && num("tx_rate") == 1e6);
        CHECK(num("tx_ahead") <= 0.51);
        const double closes = num("closedevice");
        tx->close();
        CHECK(num("tx_ends") == 1 && num("closedevice") == closes + 1);
        // a device without the TX option: the open fails with the reason
        setv("no_tx", 1);
        err.clear();
        auto tx2 = native::makeSpectranTx(v6);
        CHECK(!tx2->open(tt, err));
        CHECK(err.find("iqtransmitter") != std::string::npos);
        setv("no_tx", 0);
    }
    {
        // ---- the V6 ECO as it was measured ("eco_real" in the fake, docs/SPECTRAN-V6.md): below its lowest centre (5 MHz) the device
        // stays there at a multiple of the rate and the driver shifts and decimates. A carrier on 3.7 MHz, received at 3.6 MHz and 1 Msps,
        // must come out 100 kHz above the centre and at its level.
        setv("eco_real", 1);
        setv("tone_hz", 3.7e6);
        auto rx = native::makeSpectran(eco);
        t = TuneSettings();
        t.centerHz = 3.6e6; t.sampleRate = 1e6; t.gainDb = 30;
        err.clear();
        CHECK(rx->start(t, ring, err));
        if (!err.empty()) std::cerr << "eco below 5 MHz: " << err << '\n';
        CHECK(std::string(str("opentype")) == "spectranv6eco/iqreceiver");
        CHECK(num("cfg:main/centerfreq") == 5e6);                          // the device stays at its lowest centre ...
        CHECK(approx(num("cfg:main/spanfreq"), 6e6 / 1.5, 1e-3));          // ... at 6 times the rate (3.6 MHz is 1.4 MHz below it)
        CHECK(rx->sampleRate() == 1e6);
        CHECK(tone(ring, mag, step));
        CHECK(approx(mag, 0.5, 0.02) && approx(step, 2 * kPi * 0.1, 2e-3));
        // a retune that stays below 5 MHz and needs no other span: only the shift changes
        const double starts = num("start"), spans = num("set:main/spanfreq");
        t.centerHz = 3.65e6;
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/centerfreq") == 5e6 && num("set:main/spanfreq") == spans);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.02) && approx(step, 2 * kPi * 0.05, 2e-3));
        // up across 5 MHz while it streams: the device is tuned there, at the rate itself, without a stop
        setv("tone_hz", 7.125e6);
        t.centerHz = 7e6;
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/centerfreq") == 7e6 && approx(num("cfg:main/spanfreq"), 1e6 / 1.5, 1e-3));
        CHECK(num("start") == starts && num("rate_change_while_streaming") == 0);
        CHECK(rx->sampleRate() == 1e6);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.02) && approx(step, kPi / 4, 2e-3));
        // another rate while it streams: no stop either
        t.sampleRate = 2e6;
        setv("tone_hz", 7.25e6);
        CHECK(rx->retune(t, err));
        CHECK(num("start") == starts && approx(num("cfg:main/spanfreq"), 2e6 / 1.5, 1e-3) && rx->sampleRate() == 2e6);
        CHECK(tone(ring, mag, step) && approx(step, kPi / 4, 2e-3));
        rx->stop();
        // started above 8 MHz and tuned below it: the device is closed, reset and started on the new frequency
        t.centerHz = 10.1e6; t.sampleRate = 1e6;
        setv("tone_hz", 6.125e6);
        CHECK(rx->start(t, ring, err));
        const double resets = num("resets"), opens = num("opendevice");
        t.centerHz = 6e6;
        CHECK(rx->retune(t, err));
        CHECK(num("resets") == resets + 1 && num("opendevice") == opens + 1 && num("cfg:main/centerfreq") == 6e6);
        CHECK(tone(ring, mag, step) && approx(step, kPi / 4, 2e-3));
        rx->stop();
        // a start that reaches the running state and delivers nothing: closed, reset and opened again, once
        setv("stuck_starts", 1);
        const double resets2 = num("resets");
        err.clear();
        CHECK(rx->start(t, ring, err));
        CHECK(num("resets") == resets2 + 1 && num("stuck_starts") == 0);
        CHECK(tone(ring, mag, step) && approx(step, kPi / 4, 2e-3));
        rx->stop();
        setv("tone_hz", 0);
        // the transmitter after the receiver: a reset before it is opened. Below its lowest frequency (22 MHz) it refuses, with that frequency
        const double resets3 = num("resets");
        auto tx = native::makeSpectranTx(ecoTx);
        TxTune tt;
        tt.centerHz = 7.1e6; tt.sampleRate = 1e6; tt.gainDb = -30;
        err.clear();
        CHECK(!tx->open(tt, err));
        CHECK(err.find("22 MHz") != std::string::npos);
        CHECK(num("resets") == resets3 + 1);
        tt.centerHz = 433.92e6;
        err.clear();
        CHECK(tx->open(tt, err));
        CHECK(num("cfg:main/centerfreq") == 433.92e6 && num("cfg:main/spanfreq") == 20e6);
        tx->close();
        setv("eco_real", 0);
    }
    {
        // ---- the V6 ECO's RX+TX entry: opened as a transceiver, the transmitter off until something is sent
        setv("eco_real", 1);
        setv("trx_gap", 0.5);
        std::vector<cf32> sig(100000, cf32(0.5f, 0.f));
        t = TuneSettings();
        t.centerHz = 433.92e6; t.sampleRate = 2e6; t.gainDb = 30;
        t.radio = {{"dcfix", "20000"}};   // the fast DC offset correction 20 kHz wide
        auto rx = native::makeSpectran(ecoTrx);
        err.clear();
        CHECK(rx->start(t, ring, err));
        if (!err.empty()) std::cerr << "start: " << err << '\n';
        CHECK(num("cfg:calibration/SpectranV6EcoDCFastOffset1/frequency") == 20000 && std::string(str("cfg:calibration/SpectranV6EcoDCFastOffset1/bypass")) == "false");
        t.radio = {{"dcfix", "off"}};      // and off, while it streams
        CHECK(rx->retune(t, err) && std::string(str("cfg:calibration/SpectranV6EcoDCFastOffset1/bypass")) == "true");
        t.radio.clear();
        // Keep again: back to what the device had (the stand-in has no width of its own: the 400 kHz read on a V6 ECO)
        CHECK(rx->retune(t, err) && std::string(str("cfg:calibration/SpectranV6EcoDCFastOffset1/bypass")) == "false" && num("cfg:calibration/SpectranV6EcoDCFastOffset1/frequency") == 400e3);
        CHECK(std::string(str("opentype")) == "spectranv6eco/iqtransceiver");
        // the receiver is tuned beside the band it delivers (half the rate and 1 MHz above): around its own centre the noise rises
        CHECK(num("cfg:main/centerfreqrx") == 433.92e6 + 2e6 && num("cfg:main/demodcenterfreq") == 433.92e6);
        CHECK(num("cfg:main/spanfreq") == 20e6 && approx(num("cfg:main/demodspanfreq"), 2e6 / 1.5, 1e-3));
        CHECK(std::string(str("cfg:device/transmittermode")) == "Off" && std::string(str("cfg:device/transmitterautomute")) == "true");
        CHECK(rx->sampleRate() == 2e6);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01) && approx(step, kPi / 4, 1e-3));
        // the transmitter of the same entry: no second open, switched on for the transmission (the packets wait for the receiver to be back)
        auto tx = native::makeSpectranTx(ecoTrx);
        TxTune tt;
        tt.centerHz = 434.5e6; tt.sampleRate = 1e6; tt.gainDb = -30;
        const double opens = num("opendevice"), closes = num("closedevice"), sent = num("tx_samples"), ends = num("tx_ends");
        err.clear();
        CHECK(tx->open(tt, err));
        if (!err.empty()) std::cerr << "tx open: " << err << '\n';
        CHECK(tx->fullDuplex() && num("opendevice") == opens);
        CHECK(std::string(str("cfg:device/transmittermode")) == "Stream" && num("cfg:main/centerfreqtx") == 434.5e6 && num("cfg:main/transgain") == -30);
        CHECK(tx->write(sig.data(), sig.size(), err));
        CHECK(num("tx_samples") == sent + 100000 && num("tx_startfreq") == 434.5e6 - 0.5e6 && num("tx_rate") == 1e6);
        CHECK(num("tx_while_off") == 0 && num("tx_in_gap") == 0 && num("send_wrong_mode") == 0);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));     // the receiver goes on
        // the receiver is retuned and gets a new rate while the transmitter sends: neither stops the other
        t.centerHz = 435e6; err.clear();
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/centerfreqrx") == 435e6 + 2e6 && num("cfg:main/demodcenterfreq") == 435e6);
        t.sampleRate = 3e6; err.clear();
        CHECK(rx->retune(t, err));
        CHECK(approx(num("cfg:main/demodspanfreq"), 2e6, 1e-3) && num("cfg:main/spanfreq") == 20e6 && rx->sampleRate() == 3e6);
        CHECK(tx->write(sig.data(), sig.size(), err));
        CHECK(tone(ring, mag, step) && approx(step, kPi / 4, 1e-3));
        // the transmitter moves while it sends: its next packets say the new frequency (that is what moves a V6 ECO), the gain is taken,
        // and the rate stays what it was opened with
        tt.centerHz = 436e6; tt.gainDb = -35; err.clear();
        CHECK(tx->retune(tt, err));
        CHECK(num("cfg:main/centerfreqtx") == 436e6 && num("cfg:main/transgain") == -35);
        CHECK(tx->write(sig.data(), sig.size(), err));
        CHECK(num("tx_startfreq") == 436e6 - 0.5e6 && num("tx_rate") == 1e6);
        {
            TxTune other = tt;
            other.sampleRate = 2e6; err.clear();
            CHECK(!tx->retune(other, err));
            CHECK(err.find("rate") != std::string::npos);
        }
        // From 14 to 22 MHz the device stays at 22 MHz, its lowest centre in this mode. The transmitter's packets say the frequency
        // itself; the receiver runs wider, and what it delivers is shifted and decimated (a carrier 100 kHz above 18 MHz comes out there)
        tt.centerHz = 18e6; err.clear();
        CHECK(tx->retune(tt, err));
        CHECK(num("cfg:main/centerfreqtx") == 22e6);
        CHECK(tx->write(sig.data(), sig.size(), err));
        CHECK(num("tx_startfreq") == 18e6 - 0.5e6);
        setv("tone_hz", 18.1e6);
        t.centerHz = 18e6; t.sampleRate = 2e6; err.clear();
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/centerfreqrx") == 22e6 && num("cfg:main/demodcenterfreq") == 22e6 && num("cfg:main/spanfreq") == 20e6);
        CHECK(rx->sampleRate() == 2e6 && num("cfg:main/demodspanfreq") * 1.5 >= 3 * 4e6 + 2e6 - 1);
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.02) && approx(step, 2 * kPi * 0.05, 2e-3));
        CHECK(tx->write(sig.data(), sig.size(), err));   // (the transmitter went on through the receiver's new span)
        // below 14 MHz: both refuse, and the device is left as it is
        tt.centerHz = 13e6; err.clear();
        CHECK(!tx->retune(tt, err));
        CHECK(err.find("22 MHz") != std::string::npos);
        t.centerHz = 13e6; err.clear();
        CHECK(!rx->retune(t, err));
        CHECK(err.find("RX entry") != std::string::npos);
        // and back up
        setv("tone_hz", 0);
        tt.centerHz = 434.5e6; tt.gainDb = -30; err.clear();
        CHECK(tx->retune(tt, err));
        t.centerHz = 435e6; t.sampleRate = 3e6; err.clear();
        CHECK(rx->retune(t, err));
        CHECK(num("cfg:main/centerfreqrx") == 435e6 + 2.5e6 && num("cfg:main/demodcenterfreq") == 435e6 && rx->sampleRate() == 3e6);
        CHECK(tx->write(sig.data(), sig.size(), err));
        CHECK(tone(ring, mag, step) && approx(step, kPi / 4, 1e-3));
        // the end: the end flags, the transmitter off again, the device still open and receiving
        tx->close();
        CHECK(num("tx_ends") == ends + 1 && std::string(str("cfg:device/transmittermode")) == "Off" && num("closedevice") == closes);
        CHECK(!tx->fullDuplex());
        CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
        // the receiver stays silent after the transmitter was switched on (seen on a V6 ECO): off and on again, once, and it is back
        {
            setv("trx_stall_once", 1);
            const double modeSets = num("set:device/transmittermode");
            err.clear();
            CHECK(tx->open(tt, err));
            CHECK(num("trx_stalls") == 1 && num("set:device/transmittermode") == modeSets + 3 && std::string(str("cfg:device/transmittermode")) == "Stream");
            CHECK(tx->write(sig.data(), sig.size(), err));
            CHECK(num("tx_in_gap") == 0);
            CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
            tx->close();
        }
        // a signal wider than the device's span is refused while it receives
        tt.sampleRate = 30e6; err.clear();
        CHECK(!tx->open(tt, err));
        CHECK(err.find("TX entry") != std::string::npos && std::string(str("cfg:device/transmittermode")) == "Off");
        tt.sampleRate = 1e6;
        // the receiver stopped while the transmitter sends: the device stays open and the transmitter goes on; it closes it at its end
        err.clear();
        CHECK(tx->open(tt, err));
        CHECK(tx->write(sig.data(), sig.size(), err));
        {
            const double closesNow = num("closedevice"), sentNow = num("tx_samples");
            rx->stop();
            CHECK(num("closedevice") == closesNow);
            err.clear();
            CHECK(tx->write(sig.data(), sig.size(), err));
            CHECK(err.empty() && num("tx_samples") == sentNow + 100000);
            // ... and the receiver comes back meanwhile: no second open, the transmitter stays on
            const double opensNow = num("opendevice");
            err.clear();
            CHECK(rx->start(t, ring, err));
            CHECK(num("opendevice") == opensNow && std::string(str("cfg:device/transmittermode")) == "Stream");
            CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
            CHECK(tx->write(sig.data(), sig.size(), err));
            rx->stop();
            CHECK(num("closedevice") == closesNow);
            tx->close();
            CHECK(num("closedevice") == closesNow + 1);
        }
        // "txidle" = ready: the transmitter is on from the start and stays on; nothing waits for the receiver
        t.radio = {{"txidle", "ready"}}; err.clear();
        CHECK(rx->start(t, ring, err));
        CHECK(std::string(str("cfg:device/transmittermode")) == "Stream");
        const double modeSets = num("set:device/transmittermode");
        const auto t0 = std::chrono::steady_clock::now();
        err.clear();
        CHECK(tx->open(tt, err));
        CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 0.3);
        CHECK(tx->write(sig.data(), sig.size(), err));
        tx->close();
        CHECK(num("set:device/transmittermode") == modeSets && std::string(str("cfg:device/transmittermode")) == "Stream");
        rx->stop();
        t.radio.clear();
        // below the transceiver's lowest frequency (22 MHz): refused, with the way out
        t.centerHz = 7.1e6; err.clear();
        CHECK(!rx->start(t, ring, err));
        CHECK(err.find("RX entry") != std::string::npos);
        rx->stop();
        t.centerHz = 433.92e6;
        // the transmitter first, with no receiver: it opens the device as a transceiver itself, with the transmitter on
        auto rxOnly = native::makeSpectran(eco);
        {
            const double opensNow = num("opendevice"), closesNow = num("closedevice"), sentNow = num("tx_samples");
            err.clear();
            CHECK(tx->open(tt, err));
            if (!err.empty()) std::cerr << "tx open (alone): " << err << '\n';
            CHECK(std::string(str("opentype")) == "spectranv6eco/iqtransceiver" && tx->fullDuplex() && num("opendevice") == opensNow + 1);
            CHECK(std::string(str("cfg:device/transmittermode")) == "Stream" && std::string(str("cfg:device/transmitterautomute")) == "true");
            CHECK(num("cfg:main/centerfreqtx") == 434.5e6 && num("cfg:main/transgain") == -30 && num("cfg:main/spanfreq") == 20e6);
            CHECK(tx->write(sig.data(), sig.size(), err));
            CHECK(num("tx_samples") == sentNow + 100000);
            // the receiver of the RX entry is refused in plain words
            err.clear();
            CHECK(!rxOnly->start(t, ring, err));
            CHECK(err.find("already open") != std::string::npos);
            rxOnly->stop();
            // the receiver of the same entry joins: no second open, the transmitter is not touched, both run
            const double modeSets = num("set:device/transmittermode");
            err.clear();
            CHECK(rx->start(t, ring, err));
            if (!err.empty()) std::cerr << "start (joining): " << err << '\n';
            CHECK(num("opendevice") == opensNow + 1 && num("set:device/transmittermode") == modeSets);
            CHECK(num("cfg:main/centerfreqrx") == 433.92e6 + 2.5e6 && approx(num("cfg:main/demodspanfreq"), 3e6 / 1.5, 1e-3) && rx->sampleRate() == 3e6);
            CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
            CHECK(tx->write(sig.data(), sig.size(), err));
            // a rate beyond the span is refused while the transmitter sends
            t.sampleRate = 45e6; err.clear();
            CHECK(!rx->retune(t, err));
            CHECK(err.find("stop the transmitter") != std::string::npos);
            rx->stop();   // (a refused rate stops the receiver; the transmitter keeps the device)
            CHECK(tx->write(sig.data(), sig.size(), err));
            t.sampleRate = 3e6; err.clear();
            CHECK(rx->start(t, ring, err));
            CHECK(num("opendevice") == opensNow + 1);
            // the transmitter ends: the receiver keeps the device, the transmitter is switched off ("txidle" off)
            tx->close();
            CHECK(num("closedevice") == closesNow && std::string(str("cfg:device/transmittermode")) == "Off");
            CHECK(tone(ring, mag, step) && approx(mag, 0.5, 0.01));
            rx->stop();
            CHECK(num("closedevice") == closesNow + 1);
            // the transmitter alone, start to end: the device is closed with it
            err.clear();
            CHECK(tx->open(tt, err));
            CHECK(tx->write(sig.data(), sig.size(), err));
            tx->close();
            CHECK(num("closedevice") == closesNow + 2 && num("tx_in_gap") == 0);
        }
        // the receiver on the RX entry: the RX+TX entry's transmitter does not get in
        err.clear();
        CHECK(rxOnly->start(t, ring, err));
        CHECK(std::string(str("opentype")) == "spectranv6eco/iqreceiver");
        err.clear();
        CHECK(!tx->open(tt, err));
        CHECK(err.find("already open") != std::string::npos && err.find("RX+TX") != std::string::npos);
        CHECK(tone(ring, mag, step));
        rxOnly->stop();
        CHECK(num("tx_while_off") == 0 && num("send_wrong_mode") == 0 && num("bad_packet") == 0 && num("bad_consume") == 0);
        setv("trx_gap", 0);
        setv("eco_real", 0);
    }
    {
        // ---- the V6 ECO sweeping by itself: finished spectra from the device, as the Sweep the sweep panel works with
        CHECK(native::spectranSweeps(eco) && !native::spectranSweeps(ecoTx) && !native::spectranSweeps(ecoTrx) && !native::spectranSweeps(v6));
        CHECK(hasKey(eco, "sweepfast") && !hasKey(ecoTrx, "sweepfast") && !hasKey(v6, "sweepfast"));
        setv("sweep_tone_hz", 433.9e6);
        t = TuneSettings();
        t.gainDb = 30;   // reference level -20 dBm
        sweep::SweepConfig sc;
        sc.startHz = 400e6; sc.stopHz = 500e6; sc.binHz = 50e3; sc.dwellSec = 0.05; sc.maxSweeps = 3;
        std::vector<sweep::Sweep> got;
        const double opens = num("opendevice"), closes = num("closedevice");
        err.clear();
        CHECK(native::runSpectranSweep(eco, t, sc, [&](const sweep::Sweep& s) { got.push_back(s); return true; }, err));
        if (!err.empty()) std::cerr << "sweep: " << err << '\n';
        CHECK(std::string(str("opentype")) == "spectranv6eco/sweepsa" && num("opendevice") == opens + 1 && num("closedevice") == closes + 1);
        CHECK(num("cfg:main/startfreq") == 400e6 && num("cfg:main/stopfreq") == 500e6 && num("cfg:main/rbwfreq") == 100e3 && num("cfg:main/reflevel") == -20);
        CHECK(std::string(str("cfg:main/fsweep")) == "true");
        CHECK(got.size() == 3);
        if (got.size() == 3) {
            const sweep::Sweep& s = got[2];
            CHECK(s.startHz == 400e6 && s.binHz == 50e3 && s.bins() == 2000 && s.floorDb.size() == 2000);
            // about 500 spectra a second went into 100 ms each (the least, whatever the dwell time); 100 MHz in 2 ms
            CHECK(s.averages >= 35 && s.averages <= 70 && approx(s.elapsedSec, 0.002, 0.3));
            // dB relative to the reference level: the noise at -100 dBm is -80, the carrier of -30 dBm is -10
            CHECK(approx(s.db[100], -80, 0.01) && std::fabs(s.floorOverallDb + 80) < 0.5);
            const size_t k = (size_t)std::llround((433.9e6 - 400e6) / 50e3);
            CHECK(approx(s.db[k], -10, 0.01));
            CHECK(s.signals.size() == 1 && std::fabs(s.signals[0].freqHz - 433.9e6) < 50e3 && approx(s.signals[0].peakDb, -10, 0.01));
        }
        // the normal speed, a step too fine for the range (widened to a million bins), and stopping from the callback and from outside
        t.radio = {{"sweepfast", "normal"}};
        sc.startHz = 9e3; sc.stopHz = 6e9; sc.binHz = 100; sc.maxSweeps = 0;
        got.clear(); err.clear();
        CHECK(native::runSpectranSweep(eco, t, sc, [&](const sweep::Sweep& s) { got.push_back(s); return false; }, err));
        CHECK(got.size() == 1 && std::string(str("cfg:main/fsweep")) == "false" && approx(num("cfg:main/rbwfreq"), 2 * (6e9 - 9e3) / 1e6, 1e-9));
        if (!got.empty()) CHECK(got[0].startHz == 9e3 && got[0].bins() == 1000000);
        t.radio.clear();
        std::atomic<bool> cancel{false};
        sc.startHz = 400e6; sc.stopHz = 500e6; sc.binHz = 50e3;
        int n = 0;
        err.clear();
        CHECK(!native::runSpectranSweep(eco, t, sc, [&](const sweep::Sweep&) { if (++n == 2) cancel = true; return true; }, err, &cancel));
        CHECK(err == "cancelled" && n == 2);
        // the device's line at 0 Hz: its skirt becomes the floor, and a carrier on the skirt is still found
        setv("sweep_zero_line", 1);
        setv("sweep_tone_hz", 1e6);
        sc.startHz = 9e3; sc.stopHz = 50e6; sc.binHz = 10e3; sc.maxSweeps = 1;
        got.clear(); err.clear();
        CHECK(native::runSpectranSweep(eco, t, sc, [&](const sweep::Sweep& s) { got.push_back(s); return true; }, err));
        CHECK(got.size() == 1);
        if (got.size() == 1) {
            const sweep::Sweep& s = got[0];
            CHECK(s.db[0] > -30 && approx(s.floorDb[0], s.db[0], 0.01) && approx(s.floorDb[10], s.db[10], 0.01));
            CHECK(s.signals.size() == 1 && std::fabs(s.signals[0].freqHz - 1e6) < 10e3 && approx(s.signals[0].peakDb, -10, 0.01));
            if (s.signals.size() != 1) for (const auto& g : s.signals) std::cerr << "  signal " << g.freqHz / 1e6 << " MHz " << g.peakDb << " dB\n";
        }
        setv("sweep_zero_line", 0);
        setv("sweep_tone_hz", 433.9e6);
        sc.startHz = 400e6; sc.stopHz = 500e6; sc.binHz = 50e3; sc.maxSweeps = 0;
        // while it receives, the device does not sweep too
        auto rx = native::makeSpectran(eco);
        t.centerHz = 433.92e6; t.sampleRate = 2e6;
        err.clear();
        CHECK(rx->start(t, ring, err));
        err.clear();
        CHECK(!native::runSpectranSweep(eco, t, sc, [&](const sweep::Sweep&) { return true; }, err));
        CHECK(err.find("already open") != std::string::npos);
        rx->stop();
        // only the RX entry of a V6 ECO
        err.clear();
        CHECK(!native::runSpectranSweep(v6, t, sc, [&](const sweep::Sweep&) { return true; }, err) && !err.empty());
        setv("sweep_tone_hz", 0);
    }
    std::error_code ec;
    fs::remove_all(dir, ec);
    if (failures) { std::cerr << failures << " failure(s)\n"; return 1; }
    std::cout << "spectran: all checks passed\n";
    return 0;
}
