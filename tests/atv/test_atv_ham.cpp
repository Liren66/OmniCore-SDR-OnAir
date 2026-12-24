// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Amateur television, transmitter to receiver: the transmit mode "hamtv" (FM-ATV with its sound subcarrier and pre-emphasis, AM-TV, narrow band TV)
// goes into the analog TV receiver, which must give back the picture and the sound. The pre-emphasis is checked against the ITU-R F.405 formula.
#include "dect2/atv/atv_emph.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_testkit.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include "../common/jobs.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <map>

using namespace dect2;
using namespace dect2::atvkit;
using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

struct Got { AtvTelemetry tel; std::shared_ptr<const AtvFrame> frame; std::vector<float> audio; };

static Got pass(const std::map<std::string, double>& opt, TxRequest r, double rate, double secs, const std::function<void(AtvReceiver&)>& setup) {
    Got g;
    const TxModeSpec* m = txModeById("hamtv");
    CHECK(m, "the mode is in the transmit table");
    if (!m) return g;
    r.modeId = "hamtv";
    txParamsApplyNumbers(txParams(*m, {}), opt, r);
    std::string err;
    auto tx = makeTxGenerator(*m, r, rate, err);
    CHECK(tx, "no generator: %s", err.c_str());
    if (!tx) return g;
    AtvReceiver rx;
    rx.setSilent(true);
    rx.setAudioTap([&](const float* l, const float*, size_t n) { g.audio.insert(g.audio.end(), l, l + n); });
    setup(rx);
    rx.configure(rate);
    std::vector<cf32> x(65536);
    uint64_t tseq = 0, fseq = 0;
    for (size_t done = 0; done < (size_t)(secs * rate); done += x.size()) {
        tx->generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
        AtvTelemetry t;
        if (rx.telemetry(t, tseq)) { tseq = t.seq; g.tel = t; }
        if (auto f = rx.frame(fseq)) g.frame = f;
    }
    return g;
}

// the mean brightness of a small patch, 0..255; x and y are shares of the picture
static double luma(const AtvFrame& f, double x, double y) {
    double s = 0; int n = 0;
    const int cx = (int)(x * f.width), cy = (int)(y * f.height), r = f.width > 100 ? 5 : 1;
    for (int j = cy - r; j <= cy + r; j++) for (int i = cx - r; i <= cx + r; i++) {
        if (i < 0 || j < 0 || i >= f.width || j >= f.height) continue;
        const uint8_t* p = &f.rgba[((size_t)j * (size_t)f.width + (size_t)i) * 4];
        s += 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2]; n++;
    }
    return n ? s / n : 0;
}

static void sound(const char* name, const Got& g, double hz, double amp, double tol, double minSnr = 25) {
    const size_t b = g.audio.size();
    CHECK(b > 48000, "%s: only %zu samples of sound", name, b);
    if (b <= 48000) return;
    const size_t a = b - 24000;
    const double f = peakTone(g.audio, a, b), v = toneAmp(g.audio, hz, a, b);
    double e = 0;
    for (size_t i = a; i < b; i++) e += (double)g.audio[i] * g.audio[i];
    e /= (double)(b - a);
    const double snr = 10 * std::log10((v * v / 2) / std::max(1e-12, e - v * v / 2));
    jprintf("%s: tone %.1f Hz, amplitude %.3f (sent %.2f), %.1f dB above the rest\n", name, f, v, amp, snr);
    CHECK(std::fabs(f - hz) < 2.5, "%s: the tone is at %.1f Hz", name, f);
    CHECK(std::fabs(v - amp) < tol, "%s: the tone's amplitude is %.3f", name, v);
    CHECK(snr > minSnr, "%s: the tone is only %.1f dB above the rest", name, snr);
}

static void picture(const char* name, const Got& g, int lines) {
    jprintf("%s: state %d, %d lines, video SNR %.1f dB, colour %d\n", name, g.tel.state, g.tel.lines, g.tel.snrDb, (int)g.tel.colour);
    CHECK(g.tel.state == 2 && g.tel.lines == lines, "%s: no picture lock", name);
    CHECK(g.tel.colour, "%s: no colour", name);
    CHECK(g.frame, "%s: no picture", name);
    if (!g.frame) return;
    // EBU bars: white, yellow, cyan, green, magenta, red, blue, black: each is darker than the one before
    double last = 1e9;
    for (int i = 0; i < 8; i++) {
        const double y = luma(*g.frame, (i + 0.5) / 8, 0.4);
        CHECK(y < last - 4, "%s: bar %d is not darker than the one before (%.0f, %.0f)", name, i, y, last);
        last = y;
    }
    CHECK(luma(*g.frame, 0.06, 0.4) > 200 && last < 40, "%s: white %.0f, black %.0f", name, luma(*g.frame, 0.06, 0.4), last);
}

int main() {
    // ---- the pre-emphasis curve, and its inverse
    for (int lines : {625, 525}) {
        const double A = lines == 525 ? 10 : 11, B = lines == 525 ? 1.306 : 0.4083, C = lines == 525 ? 28.58 : 10.21, fs = 24e6;
        for (double f : {0.02, 0.1, 0.3, 0.7, 1.5, 3.0, 5.0}) {
            AtvVideoEmphasis p, d;
            p.configure(fs, lines, true); d.configure(fs, lines, false);
            double e = 0, back = 0; int n = 0;
            const int warm = 4000, len = (int)std::lround(20 * fs / (f * 1e6));
            for (int i = 0; i < warm + len; i++) {
                const double x = std::sin(2 * M_PI * f * 1e6 * i / fs), y = p.step(x), z = d.step(y);
                if (i >= warm) { e += y * y; back = std::max(back, std::fabs(z - x)); n++; }
            }
            const double got = 10 * std::log10(2 * e / n), want = 10 * std::log10((1 + C * f * f) / (1 + B * f * f)) - A;
            CHECK(std::fabs(got - want) < 0.25, "%d lines, %.2f MHz: %.2f dB, the formula gives %.2f dB", lines, f, got, want);
            CHECK(back < 1e-6, "%d lines, %.2f MHz: the de-emphasis leaves an error of %.2g", lines, f, back);
        }
    }
    const auto fm = [](int emph, int snd) { return [=](AtvReceiver& rx) { rx.setModulation(1); rx.setFmEmphasis(emph); rx.setFmSound(snd); }; };
    TxRequest r;
    r.audioSrc = 2; r.synth.modeOpt[3] = 4;   // a continuous 1 kHz tone
    testjobs::Jobs jobs;   // the cases are independent: up to four at once, the output keeps their order
    jobs.add([=] {   // the defaults: 625 lines, sound at 6.5 MHz, pre-emphasis; the receiver finds the subcarrier by itself
        const Got g = pass({{"atv.pattern", 1}}, r, 20e6, 3.4, fm(1, -1));
        picture("FM-ATV 625", g, 625);
        sound("FM-ATV 625", g, 1000, 0.5, 0.06);
        CHECK(g.tel.soundPresent && std::fabs(g.tel.soundHz - 6.5e6) < 10e3, "FM-ATV 625: the subcarrier is at %.3f MHz", g.tel.soundHz / 1e6);
    });
    jobs.add([=] {   // 525 lines NTSC, sound at 4.5 MHz chosen by hand
        const Got g = pass({{"atv.pattern", 1}, {"hamtv.lines", 1}, {"hamtv.soundMhz", 3}}, r, 20e6, 2.4, fm(2, 4500));
        picture("FM-ATV 525", g, 525);
        sound("FM-ATV 525", g, 1000, 0.5, 0.08);
    });
    jobs.add([=] {   // no pre-emphasis, sound at 5.5 MHz from a live source
        TxRequest l = r;
        l.audioSrc = 0;
        double ph = 0;
        l.pullAudio = [&ph](float* st, int n) { for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = (float)(0.4 * std::sin(ph)); ph += 2 * M_PI * 400 / 48000; } return n; };
        const Got g = pass({{"atv.pattern", 1}, {"hamtv.emph", 0}, {"hamtv.soundMhz", 2}}, l, 20e6, 3.4, fm(0, -1));
        picture("FM-ATV live sound", g, 625);
        sound("FM-ATV live sound", g, 400, 0.4, 0.06);
    });
    jobs.add([=] {   // the sound subcarrier switched off: nothing is played and none is reported
        const Got g = pass({{"atv.pattern", 1}, {"hamtv.soundMhz", 4}}, r, 20e6, 2.4, fm(1, -1));
        CHECK(g.tel.state == 2 && g.audio.empty() && g.tel.soundHz == 0, "FM-ATV without sound: state %d, %zu samples, %.3f MHz", g.tel.state, g.audio.size(), g.tel.soundHz / 1e6);
    });
    jobs.add([=] {   // AM-TV in the layout of broadcast TV
        const Got g = pass({{"atv.pattern", 1}, {"hamtv.signal", 1}}, r, 10e6, 2.4, [](AtvReceiver&) {});
        picture("AM-TV", g, 625);
        sound("AM-TV", g, 1000, 0.5, 0.06);
    });
    for (int sig : {2, 3}) jobs.add([=] {   // narrow band TV with a live picture: white on the left, black on the right
        TxRequest l = r;
        l.videoSrc = 2;
        l.pullVideo = [](double, int w, int h, float* y, float* u, float* v) {
            for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) { y[j * w + i] = i < w / 2 ? 1.f : 0.f; u[j * w + i] = v[j * w + i] = 0; }
            return true;
        };
        const Got g = pass({{"hamtv.signal", (double)sig}}, l, 10e6, 3, [sig](AtvReceiver& rx) { rx.setModulation(sig); });
        CHECK(g.tel.state == 2 && g.tel.lines == 32, "NBTV %d: state %d, %d lines", sig, g.tel.state, g.tel.lines);
        CHECK(g.frame, "NBTV %d: no picture", sig);
        if (g.frame) {
            const double a = luma(*g.frame, 0.25, 0.5), b = luma(*g.frame, 0.75, 0.5);
            jprintf("NBTV %d: %d x %d, left %.0f, right %.0f\n", sig, g.frame->width, g.frame->height, a, b);
            CHECK(a > 180 && b < 60, "NBTV %d: left %.0f, right %.0f", sig, a, b);
        }
    });
    struct Size { int sig, lines; double fps, rate; };
    // other line counts and picture rates, at the radio's rate and at the low rates a simulator asks for (the signal is filtered down to them)
    for (const Size& z : {Size{2, 60, 5, 2e6}, Size{2, 120, 5, 2e6}, Size{2, 240, 12.5, 4e6}, Size{3, 60, 12.5, 2e6}, Size{2, 60, 5, 48e3}, Size{2, 120, 5, 240e3}}) jobs.add([=] {
        TxRequest l = r;
        l.videoSrc = 2;
        l.anyRate = l.basebandSink = z.rate < 1e6;
        l.pullVideo = [](double, int w, int h, float* y, float* u, float* v) {
            for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) { y[j * w + i] = i < w / 2 ? 1.f : 0.f; u[j * w + i] = v[j * w + i] = 0; }
            return true;
        };
        const Got g = pass({{"hamtv.signal", (double)z.sig}, {"hamtv.nbLines", (double)z.lines}, {"hamtv.nbFps", z.fps}}, l, z.rate, 4,
                           [&z](AtvReceiver& rx) { rx.setModulation(z.sig); rx.setNbtv(z.lines, z.fps); });
        CHECK(g.tel.state == 2 && g.tel.lines == z.lines, "NBTV %d lines %g/s at %.0f kHz: state %d, %d lines", z.lines, z.fps, z.rate / 1e3, g.tel.state, g.tel.lines);
        CHECK(g.frame, "NBTV %d lines: no picture", z.lines);
        if (!g.frame) return;
        const double a = luma(*g.frame, 0.25, 0.5), b = luma(*g.frame, 0.75, 0.5);
        jprintf("NBTV %d, %d lines, %g/s at %.0f kHz: %d x %d, left %.0f, right %.0f\n", z.sig, z.lines, z.fps, z.rate / 1e3, g.frame->width, g.frame->height, a, b);
        CHECK(a > 180 && b < 60, "NBTV %d lines: left %.0f, right %.0f", z.lines, a, b);
    });
    // narrow band TV on USB, LSB and VSB (hamtv.signal 4, 5, 6), and lines across as television (hamtv.nbScan 1)
    struct Side { int sig, scan, lines; double fps; };
    for (const Side& z : {Side{4, 0, 60, 5}, Side{5, 0, 60, 5}, Side{6, 0, 60, 5}, Side{2, 1, 120, 5}, Side{4, 1, 120, 5}}) jobs.add([=] {
        TxRequest l = r;
        l.videoSrc = 2;
        l.pullVideo = [](double, int w, int h, float* y, float* u, float* v) {
            for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) { y[j * w + i] = i < w / 2 ? 1.f : 0.f; u[j * w + i] = v[j * w + i] = 0; }
            return true;
        };
        const Got g = pass({{"hamtv.signal", (double)z.sig}, {"hamtv.nbScan", (double)z.scan}, {"hamtv.nbText", 0}, {"hamtv.nbLines", (double)z.lines}, {"hamtv.nbFps", z.fps}}, l, 2e6, 4,
                           [&z](AtvReceiver& rx) {
                               NbtvRadioOpts o; o.mod = z.sig == 4 ? kNbtvUsb : z.sig == 5 ? kNbtvLsb : z.sig == 6 ? kNbtvVsb : kNbtvAm;
                               rx.setNbtvRadio(o);
                               if (z.scan) rx.setRaster(6, 30, 4.0 / 3);
                               rx.setModulation(2); rx.setNbtv(z.lines, z.fps, 5, z.scan == 0);
                           });
        CHECK(g.tel.state == 2 && g.tel.lines == z.lines && g.frame, "NBTV signal %d scan %d: state %d, %d lines", z.sig, z.scan, g.tel.state, g.tel.lines);
        if (!g.frame) return;
        const double a = luma(*g.frame, 0.25, 0.5), b = luma(*g.frame, 0.75, 0.5);
        jprintf("NBTV signal %d scan %d, %d lines: %d x %d, left %.0f, right %.0f\n", z.sig, z.scan, z.lines, g.frame->width, g.frame->height, a, b);
        CHECK(a > 170 && b < 70, "NBTV signal %d scan %d: left %.0f, right %.0f", z.sig, z.scan, a, b);
    });
    // the callsign over the picture: a black band with white letters near the bottom of an all-white picture
    jobs.add([=] {
        TxRequest l = r;
        l.videoSrc = 2; l.callsign = "LY1ABC"; l.name.clear();
        l.pullVideo = [](double, int w, int h, float* y, float* u, float* v) { for (int j = 0; j < w * h; j++) { y[j] = 1.f; u[j] = v[j] = 0; } return true; };
        const Got g = pass({{"hamtv.signal", 2}, {"hamtv.nbScan", 1}, {"hamtv.nbLines", 200}, {"hamtv.nbFps", 5}}, l, 2e6, 4,
                           [](AtvReceiver& rx) { rx.setRaster(6, 30, 4.0 / 3); rx.setModulation(2); rx.setNbtv(200, 5, 5, false); });
        CHECK(g.frame, "NBTV callsign: no picture");
        if (g.frame) {
            double lo = 255;
            for (double x = 0.1; x < 0.9; x += 0.01) lo = std::min(lo, luma(*g.frame, x, 0.86));
            const double top = luma(*g.frame, 0.5, 0.3);
            jprintf("NBTV callsign: darkest in the band %.0f, picture %.0f\n", lo, top);
            CHECK(lo < 60 && top > 200, "NBTV callsign: band %.0f, picture %.0f", lo, top);
        }
    });
    // one brightness all over: no line has anything but its sync pulse to go by, and the picture must not be taken for one turned over
    for (const float level : {1.f, 0.f}) jobs.add([=] {
        TxRequest l = r;
        l.videoSrc = 2;
        l.pullVideo = [level](double, int w, int h, float* y, float* u, float* v) {
            for (int j = 0; j < w * h; j++) { y[j] = level; u[j] = v[j] = 0; }
            return true;
        };
        const Got g = pass({{"hamtv.signal", 2}}, l, 2e6, 4, [](AtvReceiver& rx) { rx.setModulation(2); });
        CHECK(g.tel.state == 2 && g.frame, "NBTV, all %s: state %d", level > 0 ? "white" : "black", g.tel.state);
        if (!g.frame) return;
        const double a = luma(*g.frame, 0.5, 0.5);
        jprintf("NBTV, all %s: state %d, brightness %.0f\n", level > 0 ? "white" : "black", g.tel.state, a);
        CHECK(level > 0 ? a > 220 : a < 30, "NBTV, all %s: brightness %.0f", level > 0 ? "white" : "black", a);
    });
    // narrow band TV with its sound carrier: the microphone, a file or the video's own sound is opened (as TxSession does, by txModeNeedsAudio) and is what
    // the receiver plays, not the generator's own 1 kHz tone
    for (const int snd : {1, 2}) for (const int src : {0, 1}) jobs.add([=] {
        const TxModeSpec& m = *txModeById("hamtv");
        const std::map<std::string, double> opt = {{"hamtv.signal", src ? 3 : 2}, {"hamtv.nbSound", snd}};
        TxRequest l = r;
        l.audioSrc = src; l.modeId = "hamtv";
        TxRequest q = l;
        txParamsApplyNumbers(txParams(m, {}), opt, q);
        CHECK(txModeNeedsAudio(m, q), "narrow band TV, sound carrier %d, audio source %d: the sound is not opened", snd, src);
        if (txModeNeedsAudio(m, q)) l.pullAudio = [ph = 0.0](float* st, int n) mutable {
            for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(ph); ph += 2 * 3.14159265358979 * 1700 / 48000; }
            return n;
        };
        const Got g = pass(opt, l, 2e6, 5, [=](AtvReceiver& rx) { rx.setModulation(src ? 3 : 2); });
        char name[64]; std::snprintf(name, sizeof name, "narrow band TV, %s sound, source %d", snd == 2 ? "AM" : "WFM", src);
        CHECK(g.tel.soundPresent && g.tel.soundSystem == (snd == 2 ? "AM" : "FM"), "%s: the receiver says '%s'", name, g.tel.soundSystem.c_str());
        sound(name, g, 1700, 0.5, 0.08, snd == 2 ? 15 : 25);   // AM hears more of the picture beside it
    });
    {   // without its sound carrier it opens nothing
        TxRequest q = r; q.modeId = "hamtv"; q.audioSrc = 0;
        txParamsApplyNumbers(txParams(*txModeById("hamtv"), {}), {{"hamtv.signal", 2}}, q);
        CHECK(!txModeNeedsAudio(*txModeById("hamtv"), q), "narrow band TV without a sound carrier opens the microphone");
    }
    {   // the width shown, and the sample rates that follow from it
        const TxModeSpec& m = *txModeById("hamtv");
        const auto width = [&](double sig, double lines, double fps, TxRequest& q) {
            q = r; q.modeId = "hamtv";
            txParamsApplyNumbers(txParams(m, {}), {{"hamtv.signal", sig}, {"hamtv.nbLines", lines}, {"hamtv.nbFps", fps}}, q);
            return txNarrowTvWidthHz(q);
        };
        TxRequest q;
        CHECK(width(0, 32, 12.5, q) == 0 && width(1, 32, 12.5, q) == 0, "a width of narrow band TV for FM-ATV or AM-TV");
        CHECK(std::fabs(width(2, 32, 12.5, q) - 21.3e3) < 200, "32 lines: %.0f Hz", txNarrowTvWidthHz(q));
        CHECK(txRequestRate(m, q, {}) == 2e6 && txMinRateHz(m, q, false) == 200e3 && txMinRateHz(m, q, true) < 24e3, "32 lines: the rates");
        CHECK(std::fabs(width(2, 60, 5, q) - 30e3) < 300, "60 lines, 5 a second: %.0f Hz", txNarrowTvWidthHz(q));
        const double w = width(2, 300, 30, q);
        CHECK(txRequestRate(m, q, {}) > 2 * w && txMinRateHz(m, q, false) > w, "300 lines, 30 a second: %.0f Hz does not fit the rates", w);
    }
    jobs.run();
    jprintf(fails ? "atv_ham: %d FAILED\n" : "atv_ham ok\n", fails.load());
    return fails ? 1 : 0;
}
