// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The ELAD FDM-DUO driver (issue #251) without a radio: the tuning word (pinned to two values read off a real FDM-DUO), the tune request layout,
// the EEPROM number decoding, the sample scale and the unpacking of the 32-bit I/Q stream at every split. The driver's steps run against a pretend
// libusb (not on Windows). NOT tested here: that a radio answers the requests (the driver is untested on hardware).
#include "dect2/source/elad.h"
#ifndef _WIN32
#include "dect2/source/source.h"
#include <libusb.h>
#include <chrono>
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#endif
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2::elad;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

#ifndef _WIN32
// The driver against a pretend libusb (defined here, so it comes before the real library): every control transfer is logged, and one step
// at a time can be refused or the sample stream kept silent.
namespace dect2 { namespace native {
void listElad(std::vector<DeviceInfo>& out);
std::unique_ptr<IqSource> makeElad(const DeviceInfo& d);
} }
struct libusb_context { int n; };
struct libusb_device { int n; };
struct libusb_device_handle { int n; };
namespace {
libusb_context gCtx; libusb_device gDev; libusb_device_handle gHandle;
struct Ctl { int type, req, value, index, len; };
std::vector<Ctl> ctls;
std::mutex mu;
std::set<libusb_transfer*> flying, cancelled;
int refuse = -1;   // the control transfer (counted from 0) that fails
bool silent = false;
}
extern "C" {
int LIBUSB_CALL libusb_init(libusb_context** c) { *c = &gCtx; return 0; }
ssize_t LIBUSB_CALL libusb_get_device_list(libusb_context*, libusb_device*** l) { static libusb_device* d[2] = {&gDev, nullptr}; *l = d; return 1; }
void LIBUSB_CALL libusb_free_device_list(libusb_device**, int) {}
static int gPid = 0x061c;
int LIBUSB_CALL libusb_get_device_descriptor(libusb_device*, libusb_device_descriptor* d) { std::memset(d, 0, sizeof *d); d->idVendor = 0x1721; d->idProduct = (uint16_t)gPid; return 0; }
uint8_t LIBUSB_CALL libusb_get_bus_number(libusb_device*) { return 1; }
uint8_t LIBUSB_CALL libusb_get_device_address(libusb_device*) { return 2; }
int LIBUSB_CALL libusb_open(libusb_device*, libusb_device_handle** h) { *h = &gHandle; return 0; }
void LIBUSB_CALL libusb_close(libusb_device_handle*) {}
int LIBUSB_CALL libusb_get_configuration(libusb_device_handle*, int* c) { *c = 1; return 0; }
int LIBUSB_CALL libusb_set_configuration(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_claim_interface(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_release_interface(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_kernel_driver_active(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_detach_kernel_driver(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_control_transfer(libusb_device_handle*, uint8_t type, uint8_t req, uint16_t value, uint16_t index, unsigned char* data, uint16_t len, unsigned int) {
    const int n = (int)ctls.size();
    ctls.push_back({type, req, value, index, len});
    if (n == refuse) return LIBUSB_ERROR_PIPE;
    if (type == 0xC0 && data) {
        std::memset(data, 0, len);
        if (len == 1) data[0] = req == 0xE1 ? (uint8_t)(index >> 8) : req;   // the radio echoes the command
    }
    return len;
}
libusb_transfer* LIBUSB_CALL libusb_alloc_transfer(int) { return new libusb_transfer(); }
void LIBUSB_CALL libusb_free_transfer(libusb_transfer* t) { delete t; }
int LIBUSB_CALL libusb_submit_transfer(libusb_transfer* t) { std::lock_guard<std::mutex> lk(mu); flying.insert(t); return 0; }
int LIBUSB_CALL libusb_cancel_transfer(libusb_transfer* t) { std::lock_guard<std::mutex> lk(mu); if (!flying.count(t)) return LIBUSB_ERROR_NOT_FOUND; cancelled.insert(t); return 0; }
int LIBUSB_CALL libusb_handle_events_timeout_completed(libusb_context*, struct timeval*, int*) {
    std::vector<libusb_transfer*> end;
    {
        std::lock_guard<std::mutex> lk(mu);
        for (auto* t : flying) if (!silent || cancelled.count(t)) end.push_back(t);
        for (auto* t : end) flying.erase(t);
    }
    for (auto* t : end) {
        bool c; { std::lock_guard<std::mutex> lk(mu); c = cancelled.erase(t) > 0; }
        t->status = c ? LIBUSB_TRANSFER_CANCELLED : LIBUSB_TRANSFER_COMPLETED;
        t->actual_length = c ? 0 : 512;
        t->callback(t);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return 0;
}
}

static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }

static void driverSteps() {
    using namespace dect2;
    const DeviceInfo::Kind kind = DeviceInfo::Native;
    for (int model = 0; model < 2; model++) {
        const bool s2 = model == 0;
        gPid = s2 ? 0x061c : 0x061a;
        DeviceInfo d; d.kind = kind; d.board = s2 ? "elad-s2" : "elad"; d.nativeArgs = "usb:1-2";
        TuneSettings t; t.centerHz = 7.1e6; t.sampleRate = 192000;
        IqRing ring; ring.setCapacity(1 << 16);
        auto run = [&](int bad, bool quiet, bool& ok) {
            ctls.clear(); refuse = bad; silent = quiet;
            auto src = native::makeElad(d);
            std::string err;
            ok = src->start(t, ring, err);
            src->stop();
            return err;
        };
        bool ok = false;
        std::string err = run(-1, false, ok);
        CHECK(ok && err.empty());
        if (s2) {   // the S2's sequence, pinned: two EEPROM reads, tune, filter, run, and run off at the stop
            const Ctl want[] = {{0xC0, 0xA2, 0x4024, 0x0151, 4}, {0xC0, 0xA2, 0x4028, 0x0151, 4}, {0x40, 0xF2, -1, -1, 2},
                                {0xC0, 0xF7, 0x03, 0x0002, 1}, {0xC0, 0xE9, 1, 0, 1}, {0xC0, 0xE9, 0, 0, 1}};
            const uint32_t w = elad::tuningWord(7.1e6, elad::kClockHz);
            CHECK(ctls.size() == 6);
            for (size_t i = 0; i < 6 && i < ctls.size(); i++) {
                CHECK(ctls[i].type == want[i].type && ctls[i].req == want[i].req && ctls[i].len == want[i].len);
                CHECK(ctls[i].value == (i == 2 ? (int)(w & 0xFFFF) : want[i].value) && ctls[i].index == (i == 2 ? (int)(w >> 16) : want[i].index));
            }
        }
        // each step refused in turn: the message names it; only tune and start stop the radio from starting
        const struct { const char* code; bool fatal; } s2Steps[] = {{"E251015", false}, {"E251016", false}, {"E251008", true}, {"E251014", false}, {"E251007", true}},
            duoSteps[] = {{"E251015", false}, {"E251016", false}, {"E251009", false}, {"E251011", false}, {"E251003", true}, {"E251002", true}};
        for (int i = 0; i < (s2 ? 5 : 6); i++) {
            const auto st = s2 ? s2Steps[i] : duoSteps[i];
            err = run(i, false, ok);
            if (!has(err, st.code) || ok == st.fatal) { printf("FAIL %s step %d: ok=%d '%s'\n", s2 ? "S2" : "DUO", i, ok, err.c_str()); failures++; }
        }
        err = run(-1, true, ok);
        CHECK(!ok && has(err, s2 ? "E251013" : "E251012"));
        if (s2) {   // a new rate while running: the source reports it, so the engine restarts it
            refuse = -1; silent = false;
            auto src = native::makeElad(d);
            CHECK(src->start(t, ring, err));
            t.sampleRate = 3072000;
            CHECK(src->retune(t, err) && src->sampleRate() == 3072000);
            src->stop();
        }
    }
}
#endif

static void le32(std::vector<uint8_t>& v, int32_t x) { for (int i = 0; i < 4; i++) v.push_back((uint8_t)((uint32_t)x >> (8 * i))); }

int main() {
    // ids: only the FDM-DUO
    CHECK(isDuo(0x1721, 0x061a));
    CHECK(!isDuo(0x1721, 0x061c));   // an FDM-S2 needs a firmware load OnAir does not do
    CHECK(!isDuo(0x1df7, 0x061a));

    // tuning word, against the radio's own read-back (clock corrected by this unit's EEPROM -2678 Hz)
    const double clk = kClockHz - 2678.0;
    CHECK(tuningWord(940000.0, clk) == 0x01F55821u);
    CHECK(tuningWord(991300.0, clk) == 0x0210B471u);
    CHECK(tuningWord(0.0, clk) == 0u);
    CHECK(tuningWord(-5.0, clk) == 0u);              // negative is clamped to zero
    CHECK(tuningWord(clk, clk) == 0u);               // a whole clock wraps to phase zero
    CHECK(tuningWord(clk / 2, clk) == 0x80000000u);
    CHECK(tuningWord(1e6, 0.0) == 0u);               // no clock, no word

    // request layout: word 0x01F55821 -> value 0x5821, index sub 0xF2 | 0xF5, payload [0x01, 0x00]
    const TuneRequest t = tuneRequest(0x01F55821u);
    CHECK(t.value == 0x5821 && t.index == 0xF2F5 && t.data[0] == 0x01 && t.data[1] == 0x00);
    const TuneRequest t2 = tuneRequest(0xFFFFFFFFu);
    CHECK(t2.value == 0xFFFF && t2.index == 0xF2FF && t2.data[0] == 0xFF);
    CHECK(gatewayIndex(kSubFifoInit) == 0xE800 && gatewayIndex(kSubFifoRun) == 0xE900);

    // the start acknowledgement is the run code echoed
    const uint8_t ok[1] = {0xE9}, bad[1] = {0x00};
    CHECK(fifoStartAcked(ok, 1) && !fifoStartAcked(bad, 1) && !fifoStartAcked(ok, 0));

    // EEPROM numbers: little-endian; an unprogrammed (0xFF) float is a NaN and refused
    int32_t i = 0; float f = 0;
    const uint8_t neg[4] = {0x72, 0xF5, 0xFF, 0xFF};   // -2702
    CHECK(eepromI32(neg, 4, i) && i == -2702);
    CHECK(!eepromI32(neg, 3, i));
    const uint8_t one[4] = {0x00, 0x00, 0x80, 0x3F};
    CHECK(eepromF32(one, 4, f) && f == 1.0f);
    const uint8_t blank[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    CHECK(!eepromF32(blank, 4, f));
    CHECK(!eepromF32(one, 2, f));

    // scale: the DUO's fixed 21.4 dB, plus the unit's offset
    CHECK(std::fabs(sampleScale(0.0f) - std::pow(10.0f, 21.4f / 20.0f)) < 1e-3f);
    CHECK(std::fabs(sampleScale(-21.4f) - 1.0f) < 1e-4f);

    // unpacking: full scale maps to +1 / -1 (times the scale), I before Q
    std::vector<uint8_t> w;
    le32(w, INT32_MAX); le32(w, INT32_MIN); le32(w, 0); le32(w, 1 << 30);
    std::vector<std::complex<float>> out;
    Unpacker u;
    u.feed(w.data(), w.size(), out);
    CHECK(out.size() == 2);
    CHECK(std::fabs(out[0].real() - 1.0f) < 1e-6f && std::fabs(out[0].imag() + 1.0f) < 1e-6f);
    CHECK(out[1].real() == 0.0f && std::fabs(out[1].imag() - 0.5f) < 1e-6f);
    u.setScale(0.5f);
    out.clear();
    u.feed(w.data(), 8, out);
    CHECK(out.size() == 1 && std::fabs(out[0].real() - 0.5f) < 1e-6f);

    // every split of the stream (inside a component, between I and Q, between samples) gives the same samples
    for (size_t cut = 0; cut <= w.size(); cut++) {
        Unpacker a;
        a.setScale(1.0f);
        std::vector<std::complex<float>> o;
        a.feed(w.data(), cut, o);
        a.feed(w.data() + cut, w.size() - cut, o);
        CHECK(o.size() == 2);
        if (o.size() == 2) CHECK(std::fabs(o[0].real() - 1.0f) < 1e-6f && std::fabs(o[1].imag() - 0.5f) < 1e-6f);
    }
    // a lone I is held back; reset drops it
    Unpacker h;
    out.clear();
    h.feed(w.data(), 4, out);
    CHECK(out.empty());
    h.reset();
    h.feed(w.data() + 4, 8, out);   // after reset: Q-looking word is now an I, the next is its Q
    CHECK(out.size() == 1);

    // ---- FDM-S2 (gr-elad's S2 path): its id, the direct tune request, the band filter byte and the 16-bit samples of 6144 kHz
    CHECK(isS2(0x1721, 0x061c) && !isS2(0x1721, 0x061a) && isElad(0x1721, 0x061c) && isElad(0x1721, 0x061a) && !isElad(0x1721, 0x0611));
    {
        const S2Tune t = s2TuneRequest(0x12345678u);
        CHECK(t.value == 0x5678 && t.index == 0x1234 && t.data[0] == 0x34 && t.data[1] == 0);
    }
    CHECK(s2FilterByte(7.1e6, false) == 0x03 && s2FilterByte(100e6, false) == 0x02 && s2FilterByte(145e6, false) == 0x04);
    CHECK(s2FilterByte(7.1e6, true) == 0x0B);
    CHECK(s2SampleBytes(192000) == 4 && s2SampleBytes(3072000) == 4 && s2SampleBytes(6144000) == 2);
    {
        Unpacker u16; u16.setBytes(2);
        const uint8_t b16[] = {0x00, 0x40, 0x00, 0xC0};   // I +0.5, Q -0.5
        std::vector<std::complex<float>> o16;
        u16.feed(b16, 3, o16); u16.feed(b16 + 3, 1, o16);   // split inside a sample
        CHECK(o16.size() == 1 && std::fabs(o16[0].real() - 0.5f) < 1e-6f && std::fabs(o16[0].imag() + 0.5f) < 1e-6f);
    }

#ifndef _WIN32
    driverSteps();
#endif

    if (failures) { printf("%d failure(s)\n", failures); return 1; }
    printf("elad: ok\n");
    return 0;
}
