// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// wxsat links end to end on the built-in test signal, with the real impairments: carrier offset, Doppler rate, clock error, noise sweep.
#include "dect2/wxsat/wxsat_gen.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "dect2/wxsat/wxsat_tel.h"
#include "dect2/hrpt/hrpt_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Case { int profile; double rate, secs, snr, cfo, drift, ppm; int minLines, minOk; };

static WxsatTelemetry run(const Case& k) {
    WxsatGenConfig g; g.profile = k.profile; g.rate = k.rate; g.snrDb = k.snr; g.cfoHz = k.cfo; g.driftHzPerS = k.drift; g.clockPpm = k.ppm; g.seed = 7;
    WxsatGenerator gen(g);
    WxsatReceiver rx(k.profile);
    rx.configure(k.rate);
    std::vector<cf32> buf(1 << 16);
    WxsatTelemetry t;
    uint64_t seq = 0;
    for (double done = 0; done < k.secs * k.rate; done += (double)buf.size()) {
        gen.generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        if (rx.telemetry(t, seq)) seq = t.seq;
    }
    printf("  %s snr %.0f cfo %.0f drift %.0f ppm %.0f: %s; cfo %.0f, %llu ok %llu bad, %llu lines, snr %.1f, lock %.2f\n", wxProfile(k.profile).name, k.snr, k.cfo, k.drift, k.ppm,
           wxsatSummary(t).c_str(), t.cfoHz, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, (unsigned long long)t.lines, t.snrDb, t.carrierLock);
    return t;
}

static void expect(const Case& k) {
    WxsatTelemetry t = run(k);
    CHECK((int64_t)t.blocksOk >= k.minOk, "%s: %llu frames", wxProfile(k.profile).name, (unsigned long long)t.blocksOk);
    CHECK((int)t.lines >= k.minLines, "%s: %llu lines", wxProfile(k.profile).name, (unsigned long long)t.lines);
}

static void checkPixels(const WxsatTelemetry& t, int ch, int shift) {
    const WxImage* im = t.image.get();
    CHECK(im != nullptr, "no image");
    if (!im) return;
    int good = 0, seen = 0, y0 = -1, offs = 0;
    for (const auto& l : im->line) {
        if (!l) continue;
        if (y0 < 0) { y0 = l->idx; for (int y = 0; y < 400; y++) { int m = 0; for (int x = 0; x < im->width; x += 37) m += std::abs(l->px[(size_t)ch * im->width + x] - (wxsat::wxTestPixel(ch, x, y) >> shift)) <= 3; if (m > (im->width / 37) * 8 / 10) { offs = y - l->idx; break; } } }
        const int y = l->idx + offs;
        for (int x = 0; x < im->width; x += 7) { seen++; good += std::abs(l->px[(size_t)ch * im->width + x] - (wxsat::wxTestPixel(ch, x, y % 400) >> shift)) <= 3; }
    }
    printf("    pixels: %d of %d right\n", good, seen);
    CHECK(seen > 0 && good > seen * 95 / 100, "pixels %d of %d", good, seen);
}

// test_wxsat_rx real <profile> <wav IQ 16-bit stereo> [offset Hz]: a recording, untrusted input, not in git
static int realFile(int argc, char** argv) {
    int prof = atoi(argv[2]);
    FILE* f = fopen(argv[3], "rb");
    if (!f) return 2;
    unsigned char h[44];
    if (fread(h, 1, 44, f) != 44) { fclose(f); return 2; }
    const uint32_t rate = (uint32_t)h[24] | h[25] << 8 | h[26] << 16 | (uint32_t)h[27] << 24;
    const double off = argc > 4 ? atof(argv[4]) : 0;
    WxsatReceiver rx(prof);
    rx.configure(rate);
    rx.setSignalOffset(off);
    std::vector<int16_t> raw(8192);
    std::vector<cf32> b;
    WxsatTelemetry t;
    uint64_t seq = 0;
    for (;;) {
        const size_t n = fread(raw.data(), 2, raw.size(), f);
        if (n < 2) break;
        b.resize(n / 2);
        for (size_t i = 0; i < n / 2; i++) b[i] = cf32(raw[i * 2] / 32768.f, raw[i * 2 + 1] / 32768.f);
        rx.feed(b.data(), b.size());
        if (rx.telemetry(t, seq)) seq = t.seq;
    }
    fclose(f);
    printf("real %s at %u Hz: %s; cfo %.0f, %llu ok, %llu lines, snr %.1f\n", wxProfile(prof).name, rate, wxsatSummary(t).c_str(), t.cfoHz, (unsigned long long)t.blocksOk, (unsigned long long)t.lines, t.snrDb);
    if (t.image) for (int c = 0; c < t.image->channels; c++) { double m = 0; int n = 0; for (const auto& l : t.image->line) if (l) { for (int x = 0; x < t.image->width; x += 11) { m += l->px[(size_t)c * t.image->width + x]; n++; } } printf("  channel %d mean %.1f\n", c, n ? m / n : 0); }
    if (t.image && argc > 5) {   // dump the picture as PGM (first channel of each line)
        FILE* o = fopen(argv[5], "wb");
        if (o) { fprintf(o, "P5 %d %d 255\n", t.image->width, t.image->lines); std::vector<uint8_t> z((size_t)t.image->width); for (const auto& l : t.image->line) fwrite(l ? l->px.data() : z.data(), 1, (size_t)t.image->width, o); fclose(o); }
    }
    return 0;
}

// A lock on a sync word with no check of its own: `errs` are the wrong bits in each sync word of a run of frames. Returns the frames handed out.
static int confirmedFrames(const std::vector<int>& errs) {
    const uint32_t sync = 0x0BEBCC80u;
    const int bits = 464 * 8;
    wxsat::Deframer d;
    int got = 0;
    d.onFrame = [&](const uint8_t*) { got++; };
    d.configure(sync, 32, bits, 3, 5);
    d.setConfirm(true);
    for (int e : errs) {
        const uint32_t w = sync ^ ((1u << e) - 1u);
        for (int b = 31; b >= 0; b--) d.push((int)(w >> b & 1));
        for (int i = 32; i < bits; i++) d.push(i & 1);   // alternating bits hold no sync word
    }
    return got;
}

// ---- the no-signal gate, broken samples, block sizes, one receiver through several signals ----
static std::vector<cf32> signalOf(int profile, double rate, double secs, double snr, double cfo, uint32_t seed) {
    WxsatGenConfig g; g.profile = profile; g.rate = rate; g.snrDb = snr; g.cfoHz = cfo; g.clockPpm = 20; g.seed = seed;
    WxsatGenerator gen(g);
    std::vector<cf32> v((size_t)(secs * rate));
    gen.generate(v.data(), v.size());
    return v;
}
static WxsatTelemetry telOf(WxsatReceiver& rx) { rx.flush(); WxsatTelemetry t; rx.telemetry(t, 0); return t; }
// feeds v from its start again and again for `total` samples in blocks of an odd size; returns the share of the input let go by
static double feedLoop(WxsatReceiver& rx, const std::vector<cf32>& v, uint64_t total) {
    const uint64_t idle0 = rx.idleInputSamples();
    const size_t bl = 65521;
    size_t at = 0;
    for (uint64_t done = 0; done < total; done += bl) { if (at + bl > v.size()) at = (at + bl) % 997; rx.feed(&v[at], bl); at += bl; }
    return (double)(rx.idleInputSamples() - idle0) / (double)total;
}

static void gateCases() {
    const double fs = 45e6;
    std::mt19937 rng(21);
    std::normal_distribution<float> nd(0.f, 0.3f);
    std::vector<cf32> noise((size_t)1 << 21);
    for (auto& v : noise) v = cf32(nd(rng), nd(rng));
    const std::vector<cf32> weak = signalOf(kWxElektroRdas, fs, 0.06, 1, -180e3, 5);
    {   // 20 s of noise, then a weak signal
        WxsatReceiver rx(kWxElektroRdas); rx.configure(fs);
        const double idle = feedLoop(rx, noise, (uint64_t)(20 * fs));
        CHECK(telOf(rx).blocksOk == 0 && idle > 0.85, "20 s of noise: %.2f let go by", idle);
        rx.feed(weak.data(), weak.size());
        const uint64_t ok = telOf(rx).blocksOk;
        printf("  RDAS 1 dB after 20 s of noise: %llu frames in 0.06 s\n", (unsigned long long)ok);
        CHECK(ok >= 170, "weak signal after noise: %llu frames", (unsigned long long)ok);
    }
    {   // noise shaped by a narrow filter
        std::vector<cf32> shaped(noise.size());
        cf32 s(0, 0);
        for (size_t i = 0; i < noise.size(); i++) { s += noise[i]; if (i >= 60) s -= noise[i - 60]; shaped[i] = s * 0.1f; }
        WxsatReceiver rx(kWxElektroRdas); rx.configure(fs);
        const double idle = feedLoop(rx, shaped, (uint64_t)(1 * fs));
        printf("  RDAS shaped noise: %.2f let go by\n", idle);
        CHECK(idle > 0.85, "shaped noise: %.2f let go by", idle);
    }
    {   // a steady carrier and a DC spike: rest, and the signal that comes up with them is found at once, at its own frequency
        const auto spurs = [](std::vector<cf32> v) { for (size_t i = 0; i < v.size(); i++) { const double w = 0.7 * (double)i; v[i] += cf32(0.1f + 0.15f * (float)std::cos(w), 0.15f * (float)std::sin(w)); } return v; };
        WxsatReceiver rx(kWxElektroRdas); rx.configure(fs);
        const double idle = feedLoop(rx, spurs(noise), (uint64_t)(1 * fs));
        const std::vector<cf32> v = spurs(signalOf(kWxElektroRdas, fs, 0.06, 9, 150e3, 6));
        rx.feed(v.data(), v.size());
        const WxsatTelemetry t = telOf(rx);
        printf("  RDAS steady carrier and DC: %.2f let go by, then %llu frames, cfo %.0f\n", idle, (unsigned long long)t.blocksOk, t.cfoHz);
        CHECK(idle > 0.8, "steady carrier: %.2f let go by", idle);
        CHECK(t.blocksOk >= 170 && std::fabs(t.cfoHz - 150e3) < 3e3, "signal with a steady carrier: %llu frames, cfo %.0f", (unsigned long long)t.blocksOk, t.cfoHz);
    }
    {   // a two phase signal of another kind has the line but never a frame sync: short looks with rests, and RDAS after it is found soon
        std::vector<cf32> other(noise.size());
        float b = 1;
        for (size_t i = 0; i < other.size(); i++) { if (i % 5 == 0) b = (rng() & 1) ? 0.5f : -0.5f; other[i] = cf32(b, 0.3f * b) + noise[i] * 0.2f; }
        WxsatReceiver rx(kWxElektroRdas); rx.configure(fs);
        const double idle = feedLoop(rx, other, (uint64_t)(1.5 * fs));
        const std::vector<cf32> v = signalOf(kWxElektroRdas, fs, 0.25, 9, 150e3, 6);
        rx.feed(v.data(), v.size());
        const uint64_t ok = telOf(rx).blocksOk;
        printf("  RDAS on another station: %.2f let go by, then %llu frames in 0.25 s\n", idle, (unsigned long long)ok);
        CHECK(idle > 0.6, "another station: %.2f let go by", idle);
        CHECK(ok >= 100, "RDAS after another station: %llu frames", (unsigned long long)ok);
    }
    {   // broken samples in the signal cost their own stretch only
        std::vector<cf32> v = signalOf(kWxElektroRdas, fs, 0.1, 9, 150e3, 9);
        const float inf = INFINITY, nan = NAN;
        for (size_t i = 1000000; i < 1000400; i++) v[i] = i % 4 == 0 ? cf32(nan, 0) : i % 4 == 1 ? cf32(0, inf) : i % 4 == 2 ? cf32(1e30f, -1e9f) : cf32(3e8f, 0);
        WxsatReceiver rx(kWxElektroRdas); rx.configure(fs);
        rx.feed(v.data(), v.size());
        const WxsatTelemetry t = telOf(rx);
        printf("  RDAS with broken samples: %llu frames, snr %.1f\n", (unsigned long long)t.blocksOk, t.snrDb);
        CHECK(t.blocksOk >= 360 && std::isfinite(t.snrDb) && std::isfinite(t.cfoHz), "broken samples: %llu frames", (unsigned long long)t.blocksOk);
    }
}

static void sameCases() {
    struct Sig { int profile; double rate, secs, snr, cfo; };
    // the caller's block sizes change nothing
    for (const Sig& k : {Sig{kWxElektroRdas, 45e6, 0.06, 2, 90e3}, Sig{kWxMeteorHrpt, 6e6, 0.6, 5, 9e3}, Sig{kWxAws, 6e6, 0.5, 5, -9e3}, Sig{kWxNoaaGac, 8e6, 0.4, 5, 9e3}}) {
        const std::vector<cf32> v = signalOf(k.profile, k.rate, k.secs, k.snr, k.cfo, 3);
        WxsatReceiver a(k.profile), b(k.profile);
        a.configure(k.rate); b.configure(k.rate);
        a.feed(v.data(), v.size());
        std::mt19937 rng(4);
        for (size_t i = 0; i < v.size();) { const size_t n = std::min<size_t>(v.size() - i, 1 + rng() % 5000); b.feed(&v[i], n); i += n; }
        const WxsatTelemetry x = telOf(a), y = telOf(b);
        CHECK(x.blocksOk > 5 && x.blocksOk == y.blocksOk && x.cfoHz == y.cfoHz && x.snrDb == y.snrDb && x.constellation == y.constellation,
              "%s block sizes: %llu and %llu frames, cfo %.3f and %.3f", wxProfile(k.profile).name, (unsigned long long)x.blocksOk, (unsigned long long)y.blocksOk, x.cfoHz, y.cfoHz);
    }
    // one receiver through resets, offsets and rates does what a new one does
    for (int prof : {(int)kWxElektroRdas, (int)kWxMeteorHrpt, (int)kWxAws}) {
        const bool wide = prof == kWxElektroRdas;
        WxsatReceiver one(prof);
        uint64_t before = 0;
        double lastRate = 0;
        for (const Sig& k : {Sig{prof, wide ? 45e6 : 6e6, wide ? 0.05 : 0.5, 9, 12e3}, Sig{prof, wide ? 45e6 : 6e6, wide ? 0.0311 : 0.4111, 6, -15e3}, Sig{prof, wide ? 50e6 : 8e6, wide ? 0.05 : 0.5, 6, 5e3}, Sig{prof, wide ? 45e6 : 6e6, wide ? 0.05 : 0.5, 9, -9e3}}) {
            const std::vector<cf32> v = signalOf(prof, k.rate, k.secs, k.snr, k.cfo + 20e3, 3);
            if (k.rate != lastRate) one.configure(k.rate); else one.reset();
            lastRate = k.rate;
            one.setSignalOffset(20e3);
            one.feed(v.data(), v.size());
            WxsatReceiver fresh(prof);
            fresh.configure(k.rate); fresh.setSignalOffset(20e3);
            fresh.feed(v.data(), v.size());
            const WxsatTelemetry x = telOf(one), y = telOf(fresh);
            CHECK(y.blocksOk > 5 && x.blocksOk - before == y.blocksOk && x.cfoHz == y.cfoHz && x.snrDb == y.snrDb, "%s at %.0f after others: %llu frames, a new receiver %llu; cfo %.3f, %.3f",
                  wxProfile(prof).name, k.rate, (unsigned long long)(x.blocksOk - before), (unsigned long long)y.blocksOk, x.cfoHz, y.cfoHz);
            before = x.blocksOk;
        }
    }
    // a reset in the middle of a rest on noise, and with samples still in the decimation filter
    for (const Sig& k : {Sig{kWxElektroRdas, 45e6, 0.05, 9, 12e3}, Sig{kWxNoaaDsb, 1.024e6, 1.5, 14, 900}}) {
        const std::vector<cf32> v = signalOf(k.profile, k.rate, k.secs, k.snr, k.cfo, 3);
        std::mt19937 nr(8);
        std::normal_distribution<float> nd(0.f, 0.3f);
        std::vector<cf32> noise(301 * 1024);   // three of these: not a whole number of outputs of the DSB decimation
        for (auto& x : noise) x = cf32(nd(nr), nd(nr));
        WxsatReceiver one(k.profile), fresh(k.profile);
        one.configure(k.rate); fresh.configure(k.rate);
        for (int i = 0; i < 3; i++) one.feed(noise.data(), noise.size());
        const uint64_t before = telOf(one).blocksOk;   // the count goes on through a reset, and noise makes a false DSB frame now and then
        one.reset();
        one.feed(v.data(), v.size()); fresh.feed(v.data(), v.size());
        const WxsatTelemetry x = telOf(one), y = telOf(fresh);
        CHECK(y.blocksOk > 5 && x.blocksOk - before == y.blocksOk && x.cfoHz == y.cfoHz && x.snrDb == y.snrDb && x.constellation == y.constellation, "%s after noise and a reset: %llu frames, a new receiver %llu; cfo %.3f, %.3f",
              wxProfile(k.profile).name, (unsigned long long)(x.blocksOk - before), (unsigned long long)y.blocksOk, x.cfoHz, y.cfoHz);
    }
    {   // the channel number of an RDAS frame: the generator sends one frame of channel 2, then two of channel 4; at 4 dB one frame in 40
        // would go to the wrong picture if the two copies in the header were not weighed by the size of their symbols
        const std::vector<cf32> v = signalOf(kWxElektroRdas, 45e6, 0.25, 4, 90e3, 12);
        WxsatReceiver rx(kWxElektroRdas); rx.configure(45e6);
        rx.feed(v.data(), v.size());
        const WxsatTelemetry t = telOf(rx);
        const int n = (int)t.blocksOk, ir = (int)t.vcidFrames[4], vis = (int)t.vcidFrames[2], off = std::max(std::abs(3 * vis - n) / 3, std::abs(3 * ir - 2 * n) / 3);
        printf("  RDAS channels at 4 dB: %d frames, %d and %d\n", n, ir, vis);
        CHECK(n > 900 && off <= 5, "RDAS channels: %d frames, %d of channel 4, %d of channel 2", n, ir, vis);
        uint8_t c[wxsat::kCadu] = {};
        float size[wxsat::kRdasSoft];
        for (float& x : size) x = 1.f;
        c[5] = 4 << 1; c[11] = 2 << 1;
        CHECK(wxsat::rdasVcid(c, size) == 2, "two sure copies: the fixed order");
        size[44] = 0.1f; CHECK(wxsat::rdasVcid(c, size) == 2, "the first copy is weak");
        size[44] = 1.f; size[92] = 0.1f; CHECK(wxsat::rdasVcid(c, size) == 4, "the second copy is weak");
        size[93] = 0.f; size[92] = 1.f; CHECK(wxsat::rdasVcid(c, size) == 2, "a weak symbol that does not explain it");
        c[11] = 7 << 1; CHECK(wxsat::rdasVcid(c, size) == 4, "one copy only");
    }
    // bits in groups go into the frames as they do one by one, upright and inverted, with bit errors
    std::mt19937 rng(5);
    std::vector<uint8_t> bits;
    for (int f = 0; f < 60; f++) {
        for (int g = 0; g < (f % 7 == 0 ? 333 : 0); g++) bits.push_back(rng() & 1);
        for (int i = 0; i < 1003; i++) bits.push_back((uint8_t)(((i < 32 ? 0x1ACFFC1Du >> (31 - i) & 1 : rng() & 1) ^ (rng() % 40 == 0 ? 1 : 0) ^ (f / 20 & 1)) & 1));
    }
    std::vector<uint8_t> got[2];
    wxsat::Deframer d[2];
    for (int k = 0; k < 2; k++) { d[k].onFrame = [&got, k](const uint8_t* p) { got[k].insert(got[k].end(), p, p + 126); }; d[k].configure(0x1ACFFC1Du, 32, 1003, 3, 8); }
    for (uint8_t b : bits) d[0].push(b);
    for (size_t i = 0; i < bits.size();) { const int n = (int)std::min<size_t>(bits.size() - i, 1 + rng() % 32); uint32_t w = 0; for (int k = 0; k < n; k++) w = w << 1 | bits[i + (size_t)k]; d[1].pushBits(w, n); i += (size_t)n; }
    CHECK(got[0].size() > 30 * 126 && got[0] == got[1], "bits in groups: %zu and %zu bytes", got[0].size(), got[1].size());
}

// ---- carriers far off and moving, fades, the time of a new search, the end of a recording ----
static void addNoise(std::vector<cf32>& v, size_t n, float sigma, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, sigma);
    for (size_t i = 0; i < n; i++) { const float a = nd(rng), b = nd(rng); v.emplace_back(a, b); }
}
static float sigmaOf(const std::vector<cf32>& v) { double p = 0; for (const cf32& x : v) p += std::norm(x); return (float)std::sqrt(p / (double)v.size() / 2); }

static void farOffCases() {
    for (double cfo : {450e3, -500e3, 640e3}) {   // the search goes to 0.45 / 4 of the sample rate
        const std::vector<cf32> v = signalOf(kWxAws, 6e6, 0.5, 10, cfo, 3);
        WxsatReceiver rx(kWxAws); rx.configure(6e6);
        rx.feed(v.data(), v.size());
        const WxsatTelemetry t = telOf(rx);
        printf("  AWS %.0f kHz off: %llu frames, cfo %.0f\n", cfo / 1e3, (unsigned long long)t.blocksOk, t.cfoHz);
        CHECK(t.blocksOk >= 80 && std::fabs(t.cfoHz - cfo) < 1e3, "AWS %.0f Hz off: %llu frames, cfo %.0f", cfo, (unsigned long long)t.blocksOk, t.cfoHz);
    }
    {   // the search runs on noise first and takes a wrong line: that must not hold when the signal comes
        const std::vector<cf32> sig = signalOf(kWxAws, 6e6, 1.2, 8, 400e3, 3);
        std::vector<cf32> v;
        addNoise(v, 1800000, sigmaOf(sig), 5);
        v.insert(v.end(), sig.begin(), sig.end());
        WxsatReceiver rx(kWxAws); rx.configure(6e6);
        rx.feed(v.data(), v.size());
        const uint64_t ok = telOf(rx).blocksOk;
        printf("  AWS after 0.3 s of noise: %llu frames in 1.2 s\n", (unsigned long long)ok);
        CHECK(ok >= 100, "AWS after noise: %llu frames", (unsigned long long)ok);
    }
    {   // a whole pass: the carrier goes from 2950 Hz above to 2950 Hz below; at 205 kHz the receiver works at 68 kHz
        WxsatGenConfig g; g.profile = kWxNoaaDsb; g.rate = 205e3; g.snrDb = 10; g.cfoHz = 2950; g.driftHzPerS = -59; g.clockPpm = 20; g.seed = 3;
        WxsatGenerator gen(g);
        WxsatReceiver rx(kWxNoaaDsb); rx.configure(g.rate);
        std::vector<cf32> b(20500);
        for (int i = 0; i < 1000; i++) { gen.generate(b.data(), b.size()); rx.feed(b.data(), b.size()); }
        const WxsatTelemetry t = telOf(rx);
        printf("  DSB over a pass: %llu frames, snr %.1f, cfo %.0f\n", (unsigned long long)t.blocksOk, t.snrDb, t.cfoHz);
        CHECK(t.blocksOk >= 990 && t.snrDb > 7 && std::fabs(t.cfoHz + 2950) < 100, "DSB over a pass: %llu frames, snr %.1f, cfo %.0f", (unsigned long long)t.blocksOk, t.snrDb, t.cfoHz);
    }
}

static void fadeCases() {
    {   // a fade filled with noise: the carrier loop comes back on any of the four quarter turns
        int least = 1000;
        for (uint32_t seed = 1; seed <= 8; seed++) {
            std::vector<cf32> v = signalOf(kWxAws, 6e6, 0.6, 8, 9e3, seed), n;
            addNoise(n, 60000, sigmaOf(v), seed + 100);
            std::copy(n.begin(), n.end(), v.begin() + 1800000);
            WxsatReceiver rx(kWxAws); rx.configure(6e6);
            rx.feed(v.data(), 2700000);
            const uint64_t before = telOf(rx).blocksOk;
            rx.feed(&v[2700000], v.size() - 2700000);
            least = std::min(least, (int)(telOf(rx).blocksOk - before));
        }
        printf("  AWS after a fade of 10 ms: %d frames or more in the last 0.15 s\n", least);
        CHECK(least >= 15, "AWS after a fade: %d frames in the last 0.15 s", least);
    }
    // the time of the next search counts from the last frame, not from the block the caller gave it in
    const double fs = 4e6;
    const std::vector<cf32> sig = signalOf(kWxAws, fs, 0.85, 8, 9e3, 3);   // the last frame just after 0.8 s: 1.3 - 0.8 is a little over half a second in a double
    for (double gap : {0.57, 0.63}) {
        std::vector<cf32> v = sig;
        addNoise(v, (size_t)(gap * fs), sigmaOf(sig), 6);
        v.insert(v.end(), sig.begin(), sig.begin() + 1800000);
        WxsatReceiver a(kWxAws), b(kWxAws);
        a.configure(fs); b.configure(fs);
        a.feed(v.data(), v.size());
        for (size_t i = 0; i < v.size(); i += 777) b.feed(&v[i], std::min<size_t>(777, v.size() - i));
        const WxsatTelemetry x = telOf(a), y = telOf(b);
        CHECK(x.blocksOk > 50 && x.blocksOk == y.blocksOk && x.cfoHz == y.cfoHz && x.snrDb == y.snrDb, "a gap of %.2f s: %llu frames whole, %llu in small blocks; cfo %.3f, %.3f", gap,
              (unsigned long long)x.blocksOk, (unsigned long long)y.blocksOk, x.cfoHz, y.cfoHz);
    }
}

// flush() brings out all a recording holds: the shortest lengths that give one frame more lie a frame apart, to within a few symbols (not on the
// grid of the receiver's blocks), and a frame is there as soon as its last symbol is. It changes no meter, and a second flush() does nothing.
static void flushCases() {
    struct Sig { int profile; double rate, secs; int frameSyms; };
    for (const Sig& k : {Sig{kWxAws, 6e6, 0.07, wxsat::kAwsCadu * 8}, Sig{kWxMeteorHrpt, 3e6, 0.12, wxsat::kCadu * 16}, Sig{kWxElektroRdas, 45e6, 0.01, wxsat::kCadu * 8}}) {
        const std::vector<cf32> v = signalOf(k.profile, k.rate, k.secs, 14, 9e3, 3);
        const auto frames = [&](size_t n) {
            WxsatReceiver rx(k.profile); rx.configure(k.rate);
            rx.feed(v.data(), n);
            const WxsatTelemetry x = telOf(rx), y = telOf(rx);
            CHECK(x.blocksOk == y.blocksOk && x.snrDb == y.snrDb && x.cfoHz == y.cfoHz && (x.blocksOk < 3 || x.snrDb > 9), "%s: a second flush, %llu and %llu frames, snr %.1f", wxProfile(k.profile).name,
                  (unsigned long long)x.blocksOk, (unsigned long long)y.blocksOk, x.snrDb);
            return x.blocksOk;
        };
        const double sps = k.rate / wxProfile(k.profile).symbolRate, period = k.frameSyms * sps;
        const uint64_t all = frames(v.size());
        CHECK(all > 5, "%s flush: %llu frames", wxProfile(k.profile).name, (unsigned long long)all);
        double last = 0;
        for (int f = 0; f < 4; f++) {
            size_t hi = v.size() - (size_t)(f * period), lo = hi - (size_t)(1.02 * period);
            const uint64_t want = all - (uint64_t)f;
            while (hi - lo > 1) { const size_t mid = (lo + hi) / 2; if (frames(mid) >= want) hi = mid; else lo = mid; }
            const double over = std::fmod((double)hi, period) / sps, apart = (last - (double)hi - period) / sps;
            if (f == 0) {
                const double late = over > k.frameSyms / 2 ? over - k.frameSyms : over;   // Reed-Solomon repairs an AWS frame that lacks its last symbols
                printf("  %s flush: a frame is out %.0f symbols after its end\n", wxProfile(k.profile).name, late);
                CHECK(late > -30 && late < 80, "%s flush: a frame is out %.0f symbols after its end", wxProfile(k.profile).name, late);
            }
            else CHECK(std::fabs(apart) < 12, "%s flush: frames %.0f symbols off their distance", wxProfile(k.profile).name, apart);
            last = (double)hi;
        }
    }
}

int main(int argc, char** argv) {
    if (argc > 3 && std::string(argv[1]) == "real") return realFile(argc, argv);
    if (argc > 1 && std::string(argv[1]) == "new") { gateCases(); sameCases(); farOffCases(); fadeCases(); flushCases(); printf("%d failures\n", fails); return fails != 0; }   // only these, for a quick look
    const bool sweep = argc > 1 && std::string(argv[1]) == "sweep";
    // frames without a check of their own: what noise looks like (two poor sync words) gives none, a real signal with bit errors does
    CHECK(confirmedFrames({3, 5}) == 0, "two poor sync words are not a frame: %d", confirmedFrames({3, 5}));
    CHECK(confirmedFrames({3, 16, 5, 5}) == 0, "a try that failed is not carried on: %d", confirmedFrames({3, 16, 5, 5}));
    CHECK(confirmedFrames({2, 3, 5, 5}) == 3, "a proven lock rides through poor sync words: %d", confirmedFrames({2, 3, 5, 5}));
    CHECK(confirmedFrames({0, 0, 16, 0, 0}) == 3, "a proven lock survives a lost sync word: %d", confirmedFrames({0, 0, 16, 0, 0}));
    // APT
    { Case k{kWxApt, 960e3, 12, 40, 2500, 30, 80, 15, 15}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 15 && t.state == 3, "apt lines");
      if (t.image) { int nb = 0; for (auto& l : t.image->line) if (l) nb += l->px[100 + 86] > 60 ? 1 : 0; printf("    apt line count %d\n", (int)t.image->line.size()); } }
    { Case k{kWxApt, 960e3, 10, 14, -3000, -40, -60, 10, 10}; expect(k); }
    // NOAA HRPT
    { Case k{kWxNoaaHrpt, 4e6, 3.0, 22, 18e3, -400, 40, 12, 12}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 12, "noaa hrpt frames"); CHECK(t.satName == "NOAA-19", "sat %s", t.satName.c_str()); if (t.image) checkPixels(t, 0, 2); }
    { Case k{kWxNoaaHrpt, 4e6, 2.5, 12, -25e3, 800, -30, 10, 10}; expect(k); }
    // GAC
    { Case k{kWxNoaaGac, 8e6, 1.5, 18, -30e3, 500, 30, 80, 80}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 80, "gac"); if (t.image) checkPixels(t, 1, 2); }
    // DSB (TIP frames, HIRS needs a whole 5.6 s line)
    { Case k{kWxNoaaDsb, 192e3, 12, 18, 1500, 15, 50, 1, 100}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 100, "dsb"); CHECK(t.lines >= 1, "dsb hirs lines"); }
    // Meteor HRPT
    { Case k{kWxMeteorHrpt, 4e6, 2.5, 20, 22e3, -600, 40, 3, 150}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 150, "meteor hrpt"); if (t.image) checkPixels(t, 2, 2); }
    // RDAS
    { Case k{kWxElektroRdas, 45e6, 0.5, 18, 300e3, 0, 30, 2, 400}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 400, "rdas"); CHECK(t.packets >= 50, "rdas packets %llu", (unsigned long long)t.packets); }
    { Case k{kWxArktikaRdas, 45e6, 0.4, 18, -200e3, 0, -20, 1, 200}; expect(k); }
    // Meteor HRPT and GAC on noise: no frames (a 32 bit sync word turns up by chance a few times a second)
    for (int prof : {(int)kWxMeteorHrpt, (int)kWxNoaaGac}) {
        const double fs = prof == (int)kWxMeteorHrpt ? 4e6 : 8e6;
        WxsatReceiver rx(prof);
        rx.configure(fs);
        std::mt19937 rng(7);
        std::normal_distribution<float> nd(0.f, 0.35f);
        std::vector<cf32> buf(1 << 16);
        WxsatTelemetry t;
        uint64_t seq = 0;
        for (double fed = 0; fed < 6 * fs; fed += (double)buf.size()) {
            for (auto& v : buf) v = cf32(nd(rng), nd(rng));
            rx.feed(buf.data(), buf.size());
            if (rx.telemetry(t, seq)) seq = t.seq;
        }
        CHECK(t.blocksOk == 0, "profile %d on noise: %llu frames", prof, (unsigned long long)t.blocksOk);
    }
    {   // RDAS on noise: no frames (the sync word has no check of its own), the demodulator off for most of it, a report every 0.1 s;
        // then the signal comes up and is decoded
        const double fs = 45e6;
        WxsatReceiver rx(kWxElektroRdas);
        rx.configure(fs);
        std::mt19937 rng(12);
        std::normal_distribution<float> nd(0.f, 0.35f);
        std::vector<cf32> buf(1 << 16);
        WxsatTelemetry t;
        uint64_t seq = 0, fed = 0, lastRep = 0, maxGap = 0;
        while (fed < (uint64_t)(0.4 * fs)) {
            for (auto& v : buf) v = cf32(nd(rng), nd(rng));
            rx.feed(buf.data(), buf.size()); fed += buf.size();
            if (rx.telemetry(t, seq)) { seq = t.seq; maxGap = std::max(maxGap, fed - lastRep); lastRep = fed; }
        }
        const double idle = (double)rx.idleInputSamples() / (double)fed;
        printf("  RDAS noise: %s, %llu frames, %.0f %% of the input let go by, longest gap between reports %.2f s\n", wxsatSummary(t).c_str(), (unsigned long long)t.blocksOk, 100 * idle, maxGap / fs);
        CHECK(t.blocksOk == 0, "rdas noise: %llu frames", (unsigned long long)t.blocksOk);
        CHECK(idle > 0.7, "rdas noise: only %.0f %% let go by", 100 * idle);
        CHECK(maxGap <= (uint64_t)(0.2 * fs), "rdas noise: %.2f s without a report", maxGap / fs);
        WxsatGenConfig g; g.profile = kWxElektroRdas; g.rate = fs; g.snrDb = 10; g.cfoHz = 150e3; g.seed = 8;
        WxsatGenerator gen(g);
        const uint64_t idle0 = rx.idleInputSamples();
        uint64_t firstAt = 0;
        for (uint64_t done = 0; done < (uint64_t)(0.4 * fs); done += buf.size()) {
            gen.generate(buf.data(), buf.size());
            rx.feed(buf.data(), buf.size());
            if (rx.telemetry(t, seq)) seq = t.seq;
            if (!firstAt && t.blocksOk > 0) firstAt = done + buf.size();
        }
        printf("  RDAS after the noise: %llu frames, first %.3f s after the signal started\n", (unsigned long long)t.blocksOk, firstAt / fs);
        CHECK(t.blocksOk >= 300 && firstAt > 0 && firstAt < (uint64_t)(0.06 * fs), "rdas after noise: %llu frames, first at %.3f s", (unsigned long long)t.blocksOk, firstAt / fs);
        CHECK(rx.idleInputSamples() - idle0 < (uint64_t)(0.05 * fs), "rdas: the signal was let go by");
    }
    // AWS
    { Case k{kWxAws, 6e6, 2.0, 10, 28e3, -700, 40, 40, 250}; WxsatTelemetry t = run(k); CHECK(t.blocksOk >= 250, "aws"); CHECK(t.lines >= 40, "aws lines"); if (t.image) CHECK(t.image->channels == 19, "aws ch"); }
    // GGAK
    { WxsatGenConfig g; g.profile = kWxArktikaGgak; g.rate = 240e3; g.snrDb = 20; g.cfoHz = 3000; WxsatGenerator gen(g); WxsatReceiver rx(kWxArktikaGgak); rx.configure(240e3); std::vector<cf32> b(1<<14); WxsatTelemetry t; uint64_t s=0; for (int i=0;i<400;i++){gen.generate(b.data(),b.size()); rx.feed(b.data(),b.size()); if(rx.telemetry(t,s)) s=t.seq;} printf("  GGAK: %s\n", wxsatSummary(t).c_str()); printf("  ggak state %d cfo %.0f snr %.1f ok %llu\n", t.ggak.state, t.ggak.cfoHz, t.ggak.snrDb, (unsigned long long)t.ggak.blocksOk); CHECK(t.ggak.blocksOk >= 8 && t.ggak.blocksBad == 0, "ggak frames (3 kHz off)"); CHECK(std::fabs(t.ggak.cfoHz - 3000) < 50, "ggak cfo"); }
    // GGAK at the mode's own 1.024 Msps, 2 kHz and 50 ppm off (docs/QA-SWEEP-3.9.md: the generator and the timing loop were broken before 3.9)
    { WxsatGenConfig g; g.profile = kWxArktikaGgak; g.rate = 1.024e6; g.snrDb = 10; g.cfoHz = -2000; g.clockPpm = -50; WxsatGenerator gen(g); WxsatReceiver rx(kWxArktikaGgak); rx.configure(1.024e6); std::vector<cf32> b(1<<15); WxsatTelemetry t; uint64_t s=0; for (int i=0;i<250;i++){gen.generate(b.data(),b.size()); rx.feed(b.data(),b.size()); if(rx.telemetry(t,s)) s=t.seq;} CHECK(t.ggak.blocksOk >= 8, "ggak frames at 1.024 Msps"); }
    gateCases();
    sameCases();
    farOffCases();
    fadeCases();
    flushCases();
    if (sweep) {
        for (double s : {16.0, 12.0, 10.0, 8.0, 6.0, 4.0}) { Case k{kWxNoaaHrpt, 4e6, 2.5, s, 12e3, 300, 20, 0, 0}; run(k); }
        for (double s : {14.0, 10.0, 8.0, 6.0, 4.0, 2.0}) { Case k{kWxAws, 6e6, 1.5, s, 12e3, 300, 20, 0, 0}; run(k); }
        for (double s : {20.0, 14.0, 10.0, 8.0, 6.0}) { Case k{kWxApt, 960e3, 10, s, 1000, 20, 30, 0, 0}; run(k); }
    }
    if (getenv("GGAK_T")) { for (double c : {0.0, 800.0, -2000.0}) { WxsatGenConfig g; g.profile = kWxArktikaGgak; g.rate = atof(getenv("GGAK_T")); g.snrDb = 24; g.cfoHz = c; g.amp = 0.2; WxsatGenerator gen(g); WxsatReceiver rx(kWxArktikaGgak); rx.configure(g.rate); std::vector<cf32> b(1<<14); WxsatTelemetry t; uint64_t s=0; for (int i=0;i<(int)(60*g.rate/16384);i++){gen.generate(b.data(),b.size()); rx.feed(b.data(),b.size()); if(rx.telemetry(t,s)) s=t.seq;} printf("ggak test cfo %.0f: state %d cfo %.0f snr %.1f ok %llu\n", c, t.ggak.state, t.ggak.cfoHz, t.ggak.snrDb, (unsigned long long)t.ggak.blocksOk); } }
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("ok\n");
    return 0;
}
