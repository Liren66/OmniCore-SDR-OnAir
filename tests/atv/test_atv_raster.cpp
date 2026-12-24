// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, any raster (atv_nbtv.h): line counts and picture rates beyond the mechanical systems, across the picture as TV scans it; the
// carrier in AM, FM, USB, LSB and VSB (the generator and the receiver's synchronous detector, with the BFO); and the decoder's settings by hand:
// line and picture sync off, invert video, the slicer level, the line length trim and half frames. The colour picture in every modulation, found by
// the receiver itself, and the three ways a 16:9 source is put into the frame.
#include "dect2/atv/atv_rx.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_std.h"
#include "dect2/dsp/gen_util.h"
#include "../common/jobs.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace dect2;

static std::atomic<int> fails{0};
using testjobs::jprintf;
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

// a picture against the test pattern, cell by cell; the picture is lines x alongLine() cells, each S pixels square
static double pictureError(const AtvFrame& fr, const NbtvFormat& f, int S, int pattern) {
    const int lines = f.lines, along = f.alongLine();
    double e = 0; int n = 0;
    for (int li = 1; li < lines - 1; li++) {
        for (int k = 2; k < along - 2; k++) {
            const double acr = (li + 0.5) / lines, s = (k + 0.5) / along;
            const double x = f.vertical ? acr : s, y = f.vertical ? s : acr;
            // away from the edges of bars and squares, and from the middle band of pattern 0
            if (std::fabs(x * 8 - std::round(x * 8)) < 1.5 * 8.0 / (f.vertical ? lines : along)) continue;
            if (pattern == 3 && std::fabs(y * 6 - std::round(y * 6)) < 1.5 * 6.0 / (f.vertical ? along : lines)) continue;
            if (pattern == 0 && (std::fabs(y - 0.45) < 0.05 || std::fabs(y - 0.55) < 0.05)) continue;
            const int px = f.vertical ? li * S + S / 2 : k * S + S / 2, py = f.vertical ? k * S + S / 2 : li * S + S / 2;
            if (px >= fr.width || py >= fr.height) continue;
            const uint8_t* p = &fr.rgba[((size_t)py * fr.width + (size_t)px) * 4];
            e += std::fabs(p[0] / 255.0 - nbtvTestPicture(pattern, x, y)); n++;
        }
    }
    return n ? e / n : 9;
}

// a format as TV scans it: lines across, 4:3
static NbtvFormat tvRaster(int lines, double fps) {
    NbtvFormat f = nbtvMechanical(lines, fps);
    f.vertical = false; f.aspect = 4.0 / 3;
    return f;
}

// the generator through the receiver (AtvReceiver, modulation 2 or 3)
struct RfCase {
    const char* name; NbtvFormat f; int mod; double rate, cfo, bfo, secs, cnr; int pattern; double maxErr;
};
static void rf(const RfCase& k) {
    NbtvRfConfig c; c.fmt = k.f; c.rate = k.rate; c.mod = k.mod; c.fm = k.mod == kNbtvFm; c.cfoHz = k.cfo; c.cnrDb = k.cnr; c.pattern = k.pattern;
    c.devHz = k.mod == kNbtvFm ? std::max(5000.0, 0.5 * k.f.videoBwHz()) : 5000;
    AtvNbtvRfGen g(c);
    AtvReceiver rx;
    rx.setSilent(true);
    std::vector<std::string> log;
    rx.setLogCallback([&](const std::string& m) { log.push_back(m); });
    rx.setRaster(k.f.syncFrac * 100, k.f.blackLevel * 100, k.f.aspect);
    rx.setNbtv(k.f.lines, k.f.frameHz, c.devHz / 1e3, k.f.vertical);
    NbtvRadioOpts o; o.mod = k.mod; o.bfoHz = k.bfo; o.follow = k.bfo == 0; o.devHz = c.devHz;   // bfo: by hand; 0: the receiver finds the carrier
    rx.setNbtvRadio(o);
    rx.setModulation(k.mod == kNbtvFm ? 3 : 2);
    rx.configure(c.rate);
    CHECK(rx.ready(), "%s: the receiver says %.0f sps is too little", k.name, k.rate);
    std::vector<cf32> buf(65536);
    uint64_t seq = 0, fseq = 0;
    AtvTelemetry t;
    std::shared_ptr<const AtvFrame> last;
    for (double done = 0; done < k.secs * c.rate; done += (double)buf.size()) {
        g.generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        if (rx.telemetry(t, seq)) seq = t.seq;
        if (auto fr = rx.frame(fseq)) { last = fr; fseq = fr->seq; }
    }
    const int along = k.f.alongLine(), w0 = k.f.vertical ? k.f.lines : along;
    const int S = last ? std::max(1, last->width / w0) : 1;
    const double err = last ? pictureError(*last, k.f, S, k.pattern) : 9;
    jprintf("%-34s state %d  %-28s line %.2f Hz (%+.0f ppm)  pictures %llu  SNR %.1f dB  BFO lock %.2f  error %.3f  picture %dx%d\n", k.name, t.state,
           t.system.c_str(), t.lineHz, t.lineErrPpm, (unsigned long long)t.frameCount, t.snrDb, t.bfoLock, err, last ? last->width : 0, last ? last->height : 0);
    if (t.state != 2 || err > k.maxErr) for (const auto& l : log) jprintf("    log: %s\n", l.c_str());
    CHECK(t.state == 2, "%s: line and picture sync not locked (state %d)", k.name, t.state);
    CHECK(std::fabs(t.lineHz - k.f.lineHz()) < 0.002 * k.f.lineHz(), "%s: line rate %.3f Hz, expected %.3f", k.name, t.lineHz, k.f.lineHz());
    CHECK(err < k.maxErr, "%s: picture error %.3f (limit %.3f)", k.name, err, k.maxErr);
    if (k.mod != kNbtvFm && k.cnr >= 30) CHECK(std::fabs(t.visionHz - k.cfo) < 3, "%s: the carrier reads %.1f Hz, it is at %.1f", k.name, t.visionHz, k.cfo);
    if (k.mod != kNbtvFm) CHECK(t.bfoLock > 0.5f, "%s: the detector did not hold the carrier (lock %.2f)", k.name, t.bfoLock);
}

// the decoder alone on the video (48 kHz or faster), with settings by hand
struct DecRun { uint64_t frames = 0; NbtvStatus st; std::shared_ptr<const AtvFrame> last; std::vector<std::string> log; };
static DecRun decode(const NbtvFormat& genF, const NbtvFormat& decF, const NbtvManual& m, bool invert, double secs, double rate = 48000) {
    AtvNbtvGen g(genF, rate);
    AtvNbtvDecoder d;
    d.configure(rate, decF);
    d.setManual(m);
    DecRun r;
    d.frameReady = [&](std::shared_ptr<const AtvFrame> fr) { r.last = fr; r.frames++; };
    d.log = [&](const std::string& s) { r.log.push_back(s); };
    std::vector<float> x(4800);
    for (double done = 0; done < secs * rate; done += (double)x.size()) {
        g.generate(x.data(), x.size());
        for (auto& v : x) { const float s = 2 * v - 1; v = invert ? -s : s; }
        d.process(x.data(), x.size());
    }
    r.st = d.status();
    return r;
}
static bool flipped(const DecRun& r) { for (const auto& l : r.log) if (l.find("trying the signal") != std::string::npos) return true; return false; }

int main(int argc, char** argv) {
    std::vector<std::string> only;
    if (argc > 1) { std::string a = argv[1]; size_t p = 0; while (true) { const size_t q = a.find('|', p); only.push_back(a.substr(p, q - p)); if (q == std::string::npos) break; p = q + 1; } }
    auto want = [&](const char* n) { if (only.empty()) return true; for (const auto& o : only) if (strstr(n, o.c_str())) return true; return false; };

    testjobs::Jobs jobs;
    if (want("raster")) {   // line counts and rates no named system has, scanned across as TV is, in AM and FM
        CHECK(nbtvMechanical(819, 2).lines == 819 && nbtvMechanical(819, 2).valid(), "819 lines is not a valid raster");
        CHECK(nbtvMechanical(5000, 2).lines == kNbtvMaxLines, "the line count is not limited");
        jobs.add([=] { rf({"raster 120 lines 25/s AM", tvRaster(120, 25), kNbtvAm, 10e6, 20e3, 0, 2.0, 40, 0, 0.07}); });
        jobs.add([=] { rf({"raster 200 lines 10/s FM", tvRaster(200, 10), kNbtvFm, 10e6, -20e3, 0, 2.5, 40, 0, 0.07}); });
        jobs.add([=] { rf({"raster 120 lines 25/s AM bars", tvRaster(120, 25), kNbtvAm, 10e6, 0, 0, 2.0, 40, 1, 0.07}); });   // a white left edge on every line is not a signal turned over
        jobs.add([=] { rf({"raster 405 lines 5/s AM chess", tvRaster(405, 5), kNbtvAm, 10e6, 0, 0, 2.5, 45, 3, 0.08}); });
    }
    if (want("sideband")) {   // USB, LSB and VSB with the carrier sent; the asymmetric AM filter; the BFO brings an offset carrier to the detector
        const NbtvFormat f = tvRaster(60, 12.5);
        jobs.add([=] { rf({"sideband USB 60 lines", f, kNbtvUsb, 2e6, 0, 0, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband LSB 60 lines", f, kNbtvLsb, 2e6, 0, 0, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband VSB 60 lines", f, kNbtvVsb, 2e6, 0, 0, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband USB 700 Hz off, BFO 700", f, kNbtvUsb, 2e6, 700, 700, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband LSB -400 Hz off, BFO -400", f, kNbtvLsb, 2e6, -400, -400, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband VSB 120 lines 25/s", tvRaster(120, 25), kNbtvVsb, 10e6, 0, 0, 2.0, 40, 0, 0.08}); });
        // the carrier is found by itself, however far off (within 50 kHz)
        jobs.add([=] { rf({"sideband USB 12.3 kHz off", f, kNbtvUsb, 2e6, 12345, 0, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband LSB -31 kHz off", f, kNbtvLsb, 2e6, -31017, 0, 3.0, 40, 0, 0.08}); });
        jobs.add([=] { rf({"sideband VSB 47 kHz off", f, kNbtvVsb, 2e6, 47003, 0, 3.0, 40, 0, 0.08}); });
        jobs.add([] {   // and noise alone is no carrier
            AtvNbtvRadio r; NbtvRadioOpts o; o.mod = kNbtvUsb; r.configure(2e6, nbtvMechanical(60, 12.5), o);
            genutil::NoiseSource noise(7);
            std::vector<cf32> b(65536); float worst = 0;
            for (int i = 0; i < 90; i++) { std::fill(b.begin(), b.end(), cf32(0, 0)); noise.add(b.data(), b.size(), 0.05f); r.process(b.data(), b.size()); worst = std::max(worst, r.bfoLock()); }
            CHECK(worst < 0.5f && !r.decoder().status().lineLocked, "noise alone: lock %.2f, line %d", worst, (int)r.decoder().status().lineLocked);
        });
        // by hand and 700 Hz beside it the carrier is outside the detector's narrow follower: it says so
        jobs.add([f] {
            NbtvRfConfig c; c.fmt = f; c.rate = 2e6; c.mod = kNbtvUsb; c.cfoHz = 700; c.cnrDb = 40;
            AtvNbtvRfGen g(c);
            AtvNbtvRadio r; NbtvRadioOpts o; o.mod = kNbtvUsb; o.follow = false; r.configure(c.rate, f, o);
            std::vector<cf32> b(65536);
            for (int i = 0; i < 60; i++) { g.generate(b.data(), b.size()); r.process(b.data(), b.size()); }
            jprintf("%-34s BFO lock %.2f\n", "sideband USB 700 Hz off, no BFO", r.bfoLock());
            CHECK(r.bfoLock() < 0.5f, "USB 700 Hz off without the BFO: lock %.2f, expected the indicator low", r.bfoLock());
        });
        CHECK(std::fabs(nbtvWidthHz(f, NbtvRadioOpts{kNbtvUsb}) - 1.05 * f.videoBwHz()) < 1, "USB width: %.0f Hz", nbtvWidthHz(f, NbtvRadioOpts{kNbtvUsb}));
    }
    if (want("colour")) {   // the EBU bars in colour; the receiver is only told the raster and finds the colour by itself
        struct C { const char* name; NbtvFormat f; int mod; double rate, secs; bool colour; double maxErr; };
        const NbtvFormat n32 = nbtvStandard(), tv60 = tvRaster(60, 12.5), tv120 = tvRaster(120, 25);
        const C cs[] = {{"colour 32 lines AM", n32, kNbtvAm, 1e6, 6, true, 0.09}, {"colour 32 lines USB", n32, kNbtvUsb, 1e6, 6, true, 0.09}, {"colour 60 lines USB", tv60, kNbtvUsb, 2e6, 4, true, 0.09},
                        {"colour 60 lines LSB", tv60, kNbtvLsb, 2e6, 4, true, 0.09}, {"colour 60 lines VSB", tv60, kNbtvVsb, 2e6, 4, true, 0.09}, {"colour 60 lines FM", tv60, kNbtvFm, 4e6, 4, true, 0.09},
                        {"colour 120 lines 25/s AM", tv120, kNbtvAm, 10e6, 2.5, true, 0.09}, {"grey 32 lines USB", n32, kNbtvUsb, 1e6, 6, false, 0.09}};
        for (const C& k : cs) jobs.add([k] {
            NbtvRfConfig c; c.fmt = k.f; c.fmt.colour = k.colour; c.rate = k.rate; c.mod = k.mod; c.fm = k.mod == kNbtvFm; c.cnrDb = 40; c.pattern = 1;
            c.devHz = k.mod == kNbtvFm ? std::max(5000.0, 0.5 * c.fmt.videoBwHz()) : 5000;
            AtvNbtvRfGen g(c);
            AtvNbtvRadio r; NbtvRadioOpts o; o.mod = k.mod; o.devHz = c.devHz;
            r.configure(c.rate, k.f, o);
            std::shared_ptr<const AtvFrame> last; int frames = 0;
            r.decoder().frameReady = [&](std::shared_ptr<const AtvFrame> fr) { last = fr; frames++; };
            std::vector<cf32> b(65536);
            for (double done = 0; done < k.secs * c.rate; done += (double)b.size()) { g.generate(b.data(), b.size()); r.process(b.data(), b.size()); }
            double e = 0, sat = 0; int cells = 0;
            if (last) {
                const int across = k.f.vertical ? k.f.lines : k.f.alongLine();
                for (int bar = 0; bar < 8; bar++) {   // the middle of each bar, down the picture
                    const int cx = (int)((bar + 0.5) * across / 8), px = (int)((cx + 0.5) * last->width / across);
                    float rgb[3]; atvEbuBar(bar, rgb);
                    if (!k.colour) rgb[0] = rgb[1] = rgb[2] = nbtvTestPicture(1, (bar + 0.5) / 8, 0.5);
                    for (int q = 2; q < 9; q++) {
                        const uint8_t* p = &last->rgba[((size_t)(q * last->height / 10) * last->width + px) * 4];
                        for (int i = 0; i < 3; i++) e += std::fabs(p[i] / 255.0 - rgb[i]);
                        sat = std::max(sat, (double)std::abs(p[0] - p[2])); cells += 3;
                    }
                }
            }
            const NbtvStatus st = r.decoder().status();
            const double err = cells ? e / cells : 9;
            jprintf("%-34s line %d frame %d colour %d  pictures %d  error %.3f\n", k.name, (int)st.lineLocked, (int)st.frameLocked, (int)st.colour, frames, err);
            CHECK(st.frameLocked, "%s: no picture sync", k.name);
            CHECK(st.colour == k.colour && last && last->colour == k.colour, "%s: colour %d, sent %d", k.name, (int)st.colour, (int)k.colour);
            CHECK(err < k.maxErr, "%s: colour error %.3f (limit %.3f)", k.name, err, k.maxErr);
            if (!k.colour) CHECK(sat < 1, "%s: a grey picture has colour (%.0f)", k.name, sat);
        });
    }
    if (want("weak")) {   // the picture stands on signals the sync used to be lost on (5.6: 17 dB in AM, 20 dB in USB)
        const NbtvFormat f = tvRaster(120, 12.5);
        jobs.add([=] { rf({"weak AM 17 dB", f, kNbtvAm, 2e6, 300, 0, 4.0, 17, 0, 0.17}); });
        jobs.add([=] { rf({"weak USB 20 dB", f, kNbtvUsb, 2e6, 300, 0, 4.0, 20, 0, 0.17}); });
        jobs.add([=] { rf({"weak FM 10 dB", f, kNbtvFm, 2e6, 300, 0, 4.0, 10, 0, 0.17}); });
    }
    if (want("tint")) {   // a transmitter that compresses its peaks moves the levels: a grey picture sent in colour stays grey (5.6 turned it green)
        for (int mod : {kNbtvAm, kNbtvUsb}) for (double comp : {0.0, 0.8}) jobs.add([mod, comp] {
            NbtvRfConfig c; c.fmt = tvRaster(120, 12.5); c.fmt.colour = true; c.rate = 2e6; c.mod = mod; c.cnrDb = 40; c.cfoHz = 5;
            c.pullVideo = [](double, int w, int h, float* y, float* u, float* v) {
                for (int i = 0; i < w * h; i++) { y[i] = 0.25f + 0.5f * (float)(i % w) / (float)w; u[i] = v[i] = 0; }
                return true;
            };
            c.pullAspect = [] { return 4.0 / 3; };
            AtvNbtvRfGen g(c);
            NbtvFormat f = c.fmt; f.colour = false;
            AtvNbtvRadio r; NbtvRadioOpts o; o.mod = mod; r.configure(c.rate, f, o);
            std::shared_ptr<const AtvFrame> last;
            r.decoder().frameReady = [&](std::shared_ptr<const AtvFrame> fr) { last = fr; };
            std::vector<cf32> b(65536);
            for (double done = 0; done < 4 * c.rate; done += (double)b.size()) {
                g.generate(b.data(), b.size());
                if (comp > 0) for (auto& z : b) { const float a = std::abs(z); if (a > 1e-9f) z *= (float)(std::tanh(comp * a / c.level) / comp * c.level / a); }
                r.process(b.data(), b.size());
            }
            double m[3] = {9, 9, 9}; size_t n = 0;
            if (last && last->colour) {
                m[0] = m[1] = m[2] = 0;
                for (int y = last->height / 10; y < last->height * 9 / 10; y++) for (int x = last->width / 10; x < last->width * 9 / 10; x++, n++)
                    for (int i = 0; i < 3; i++) m[i] += last->rgba[((size_t)y * last->width + (size_t)x) * 4 + (size_t)i] / 255.0;
                for (double& q : m) q /= (double)n;
            }
            const double green = m[1] - 0.5 * (m[0] + m[2]);
            jprintf("tint %-4s compression %.1f          red %.3f green %.3f blue %.3f\n", nbtvModName(mod), comp, m[0], m[1], m[2]);
            CHECK(n > 0, "tint %s %.1f: no colour picture", nbtvModName(mod), comp);
            CHECK(std::fabs(green) < 0.03 && std::fabs(m[0] - m[2]) < 0.05, "tint %s %.1f: grey came out red %.3f green %.3f blue %.3f", nbtvModName(mod), comp, m[0], m[1], m[2]);
        });
    }
    if (want("fit")) {   // a 16:9 source: its left edge is white, its right edge dark grey, its middle mid grey
        const NbtvFormat f = tvRaster(120, 12.5);
        const char* names[] = {"fit crop", "fit bars", "fit squeeze"};
        for (int fit = 0; fit < 3; fit++) jobs.add([f, fit, name = names[fit]] {
            AtvNbtvGen g(f, 1e6, 0);
            g.setFit(fit);
            g.setSource([](double, int w, int h, float* y, float* u, float* v) {
                for (int r = 0; r < h; r++) for (int x = 0; x < w; x++) { const size_t i = (size_t)r * w + x; const double q = (x + 0.5) / w; y[i] = q < 0.06 ? 1.f : q > 0.94 ? 0.25f : 0.5f; u[i] = v[i] = 0; }
                return true;
            }, [] { return 16.0 / 9; });
            std::vector<float> x((size_t)(1e6 / f.frameHz)); g.generate(x.data(), x.size());
            auto lum = [&](double px, double py) {   // the luminance at a point of the picture
                const double t = ((int)(py * f.lines) + f.activeStartFrac() + px * f.activeFrac()) / f.lineHz();
                return (x[(size_t)(t * 1e6)] - f.blackLevel) / (1 - f.blackLevel);
            };
            const double left = lum(0.02, 0.5), right = lum(0.98, 0.5), top = lum(0.5, 0.05), mid = lum(0.5, 0.5);
            jprintf("%-34s left %.2f right %.2f top %.2f middle %.2f\n", name, left, right, top, mid);
            CHECK(std::fabs(mid - 0.5) < 0.02, "%s: middle %.2f", name, mid);
            CHECK(std::fabs(left - (fit ? 1.0 : 0.5)) < 0.02 && std::fabs(right - (fit ? 0.25 : 0.5)) < 0.02, "%s: the sides are %s", name, fit ? "cut off" : "still there");
            CHECK(std::fabs(top - (fit == 1 ? 0.0 : 0.5)) < 0.02, "%s: top %.2f", name, top);
        });
    }
    if (want("manual")) {
        const NbtvFormat f = nbtvMechanical(32, 12.5);
        jobs.add([f] {   // invert video by hand: an inverted signal locks without the decoder turning it over itself
            NbtvManual m; m.polarity = -1;
            const DecRun r = decode(f, f, m, true, 5);
            const double err = r.last ? pictureError(*r.last, f, std::max(1, r.last->width / f.lines), 0) : 9;
            jprintf("%-34s line %d frame %d  pictures %llu  error %.3f  flipped %d\n", "manual invert", (int)r.st.lineLocked, (int)r.st.frameLocked, (unsigned long long)r.frames, err, (int)flipped(r));
            CHECK(r.st.lineLocked && r.st.frameLocked && err < 0.07 && !flipped(r), "invert by hand: line %d frame %d error %.3f flipped %d", (int)r.st.lineLocked, (int)r.st.frameLocked, err, (int)flipped(r));
            // and the wrong way by hand stays wrong: the setting is obeyed
            const DecRun w = decode(f, f, m, false, 5);
            CHECK(!flipped(w), "invert by hand: the decoder turned the signal over by itself");
        });
        jobs.add([f] {   // the line length: 4.5 % fast lines are outside the line loop's range, the trim brings them in
            NbtvFormat fast = f; fast.frameHz = 12.5 * 1.045;
            const DecRun a = decode(fast, f, NbtvManual(), false, 5);
            NbtvManual m; m.lineTrimPpm = (1 / 1.045 - 1) * 1e6;
            const DecRun b = decode(fast, f, m, false, 5);
            const double err = b.last ? pictureError(*b.last, f, std::max(1, b.last->width / f.lines), 0) : 9;
            jprintf("%-34s without: line %d  with: line %d frame %d error %.3f\n", "manual line length", (int)a.st.lineLocked, (int)b.st.lineLocked, (int)b.st.frameLocked, err);
            CHECK(!a.st.frameLocked, "4.5 %% fast lines locked without the trim: the test proves nothing");
            CHECK(b.st.lineLocked && b.st.frameLocked && err < 0.07, "line length trim: line %d frame %d error %.3f", (int)b.st.lineLocked, (int)b.st.frameLocked, err);
        });
        jobs.add([f] {   // line sync off: the lines run free at the right rate, the picture sync still starts each picture
            NbtvManual m; m.hSync = false;
            const DecRun r = decode(f, f, m, false, 5);
            jprintf("%-34s line %d frame %d  line %.3f Hz  pictures %llu\n", "manual line sync off", (int)r.st.lineLocked, (int)r.st.frameLocked, r.st.lineHz, (unsigned long long)r.frames);
            CHECK(r.st.lineLocked && r.st.frameLocked && std::fabs(r.st.lineHz - f.lineHz()) < 1e-6 * f.lineHz() && r.frames >= 50,
                  "line sync off: line %d frame %d line %.3f Hz pictures %llu", (int)r.st.lineLocked, (int)r.st.frameLocked, r.st.lineHz, (unsigned long long)r.frames);
        });
        jobs.add([f] {   // picture sync off: the picture wraps every `lines` lines
            NbtvManual m; m.vSync = false;
            const DecRun r = decode(f, f, m, false, 5);
            jprintf("%-34s line %d frame %d  pictures %llu\n", "manual picture sync off", (int)r.st.lineLocked, (int)r.st.frameLocked, (unsigned long long)r.frames);
            CHECK(r.st.lineLocked && r.st.frameLocked && r.frames >= 50 && r.frames <= 64, "picture sync off: line %d pictures %llu", (int)r.st.lineLocked, (unsigned long long)r.frames);
        });
        jobs.add([f] {   // half frames: every other picture
            NbtvManual m; m.halfFrames = true;
            const DecRun h = decode(f, f, m, false, 5), a = decode(f, f, NbtvManual(), false, 5);
            jprintf("%-34s pictures %llu (all: %llu)\n", "manual half frames", (unsigned long long)h.frames, (unsigned long long)a.frames);
            CHECK(a.frames >= 50 && h.frames * 2 >= a.frames - 2 && h.frames * 2 <= a.frames + 2, "half frames: %llu of %llu", (unsigned long long)h.frames, (unsigned long long)a.frames);
        });
        jobs.add([f] {   // the slicer level by hand
            NbtvManual m; m.syncLevel = 0.1f;
            const DecRun r = decode(f, f, m, false, 5);
            const double err = r.last ? pictureError(*r.last, f, std::max(1, r.last->width / f.lines), 0) : 9;
            CHECK(r.st.lineLocked && r.st.frameLocked && err < 0.07, "slicer at 10 %%: line %d frame %d error %.3f", (int)r.st.lineLocked, (int)r.st.frameLocked, err);
        });
    }
    jobs.run();
    jprintf(fails ? "atv raster: %d FAILED\n" : "atv raster: all passed\n", fails.load());
    return fails ? 1 : 0;
}
