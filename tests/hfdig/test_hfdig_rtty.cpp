// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HF digital, RTTY: the generator's audio with noise straight into the decoder (three speeds and shifts, tuning offsets, reversed, noise
// alone), then the whole way through the engine (synthetic source -> USB audio -> decoder). Quick and silent.
#include "dect2/engine/engine.h"
#include "dect2/hfdig/hfdig_gen.h"
#include "dect2/hfdig/hfdig_rtty.h"
#include "dect2/hfdig/hfdig_rx.h"
#include "dect2/hfdig/hfdig_tel.h"
#include "dect2/engine/modes.h"
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

// white noise of a given power in 3 kHz (the generator's audio has a tone of amplitude 0.5: power 0.125)
struct Noise {
    uint32_t s = 12345;
    float next() {   // sum of uniforms: close enough to a Gaussian
        float a = 0;
        for (int i = 0; i < 6; i++) { s = s * 1664525u + 1013904223u; a += (float)(s >> 8) / 16777216.f - 0.5f; }
        return a * 2.f;   // variance 6 / 12 * 4 = 2... scaled below
    }
};

// Runs seconds of the test audio at snrDb into a decoder; returns the decoded text.
static HfdigRttyTelemetry run(const SynthConfig& sc, double snrDb, double seconds, HfdigRtty& dec) {
    auto gen = makeRttyTestAudio(sc);
    const double sigma = std::sqrt(0.125 / std::pow(10.0, snrDb / 10.0) / 0.75);   // noise over 4 kHz, 3 kHz of it counts
    Noise nz;
    const double unit = std::sqrt(2.0);   // next() has a variance of 2
    std::vector<float> buf(800);
    for (size_t done = 0; done < (size_t)(seconds * 8000); done += buf.size()) {
        gen->generate(buf.data(), buf.size());
        for (float& v : buf) v += (float)(sigma / unit * nz.next());
        dec.feedAudio(buf.data(), buf.size());
    }
    HfdigRttyTelemetry t;
    dec.telemetry(t);
    return t;
}

// the text must contain the whole message and then carry on as the message, repeated, without a wrong character
static bool textOk(const std::string& text, int minCopies) {
    const std::string msg = kRttyTestText;
    const size_t first = text.find(msg);
    if (first == std::string::npos) return false;
    std::string expect;
    for (int i = 0; i < 200 && expect.size() < text.size(); i++) expect += msg;
    const std::string tail = text.substr(first);
    if (expect.compare(0, tail.size(), tail) != 0) return false;
    return (int)(tail.size() / msg.size()) >= minCopies;
}

// Whole-span decoding (#839): the shared pair decoder gives, for every speed and polarity, the text of a decoder of its own, for less work
static void pairDecoder() {
    const std::vector<int> bauds = {0, 1, 2};
    double oldCpu = 0, newCpu = 0;
    for (int si : {0, 3}) for (int bi : bauds) for (int rev = 0; rev < 2; rev++) {
        auto src = makeRttyTxAudio("RYRY CQ DE ONAIR 599 THE QUICK BROWN FOX\n", bi, si, rev != 0, 1000);
        std::vector<float> a((size_t)(30 * kHfdigAudioRate));
        src->generate(a.data(), a.size());
        Noise ns;
        for (float& v : a) v = v * 0.3f + 0.05f * ns.next();
        RttyPairDecoder p(1000, si, bauds);
        std::vector<std::unique_ptr<HfdigRtty>> one;
        for (int i = 0; i < p.count(); i++) {
            auto d = makeRttyDecoder();
            d->setBaudIndex(bauds[(size_t)i / 2]); d->setShiftIndex(si); d->setReverse(i & 1); d->setFixedPair(1000);
            one.push_back(std::move(d));
        }
        for (size_t k = 0; k < a.size(); k += 777) {
            const size_t n = std::min<size_t>(777, a.size() - k);
            const double t0 = threadCpuSecs();
            for (auto& d : one) d->feedAudio(&a[k], n);
            const double t1 = threadCpuSecs();
            p.feedAudio(&a[k], n);
            oldCpu += t1 - t0; newCpu += threadCpuSecs() - t1;
        }
        for (int i = 0; i < p.count(); i++) {
            HfdigRttyTelemetry t; one[(size_t)i]->telemetry(t);
            CHECK(t.text == p.text(i) && t.chars == p.chars(i) && t.framingErrors == p.framingErrors(i) && t.baud == p.baud(i),
                  "pair decoder %d, shift %d baud %d reverse %d: %llu chars, alone %llu", i, si, bi, rev, (unsigned long long)p.chars(i), (unsigned long long)t.chars);
        }
        CHECK(p.text(bi * 2 + rev).find("QUICK BROWN FOX") != std::string::npos, "no text: shift %d baud %d reverse %d", si, bi, rev);
        p.keepOnly(bi * 2 + rev);
        const uint64_t before = p.chars(bi * 2 + rev), other = p.chars(((bi * 2 + rev) + 1) % 6);
        p.feedAudio(a.data(), a.size());
        CHECK(p.chars(bi * 2 + rev) > before && p.chars(((bi * 2 + rev) + 1) % 6) == other, "keepOnly");
    }
    printf("one pair, every speed and polarity: %.1f ms per second alone, %.1f ms shared\n", oldCpu / 360 * 1e3, newCpu / 360 * 1e3);
}

int main() {
    struct Case { int baud, shift; double off; bool rev; double lo; const char* name; };
    const Case cases[] = {
        {0, 0, 0, false, 0, "45.45/170"}, {0, 0, 100, false, 0, "45.45/170 +100 Hz"}, {0, 0, -100, false, 0, "45.45/170 -100 Hz"},
        {1, 3, 0, false, 0, "50/450"}, {1, 3, 100, false, 0, "50/450 +100 Hz"}, {1, 3, -100, false, 0, "50/450 -100 Hz"},
        {1, 5, 0, false, 0, "50/85 (DWD 147.3 kHz)"}, {1, 5, 60, false, 0, "50/85 +60 Hz"}, {1, 5, 0, true, 0, "50/85 reversed"},
        {2, 4, 0, false, 0, "75/850"}, {2, 4, 100, false, 0, "75/850 +100 Hz"}, {2, 4, -100, false, 0, "75/850 -100 Hz"},
        {0, 0, 0, true, 0, "45.45/170 reversed"}, {3, 1, 0, false, 1500, "100/200 at 1500 Hz"}, {0, 2, 0, false, 700, "45.45/425 at 700 Hz"},
    };
    for (const Case& c : cases) {
        SynthConfig sc;
        sc.modeOpt[1] = c.baud; sc.modeOpt[2] = c.shift; sc.modeOpt[3] = c.rev;
        sc.modeVal[0] = c.lo > 0 ? c.lo + c.off : (c.off != 0 ? 2125 + c.off : 0);
        auto dec = makeRttyDecoder();
        dec->setBaudIndex(c.baud); dec->setShiftIndex(c.shift); dec->setReverse(c.rev);
        const double secs = 2300.0 / kRttyBaudTable[c.baud] + 6.0;   // a few loops
        const HfdigRttyTelemetry t = run(sc, 10.0, secs, *dec);
        const double lowHz = sc.modeVal[0] > 0 ? sc.modeVal[0] : 2125.0, shift = kRttyShiftTable[c.shift];
        const double wantMark = c.rev ? lowHz + shift : lowHz, wantSpace = c.rev ? lowHz : lowHz + shift;
        printf("%-22s state %d, mark %.1f space %.1f, chars %llu, errors %llu, quality %.2f\n", c.name, t.state, t.markHz, t.spaceHz,
               (unsigned long long)t.chars, (unsigned long long)t.framingErrors, t.quality);
        CHECK(textOk(t.text, 2), "%s: wrong text: \"%s\"", c.name, t.text.c_str());
        CHECK(std::fabs(t.markHz - wantMark) < 8 && std::fabs(t.spaceHz - wantSpace) < 8, "%s: tones %.1f / %.1f, wanted %.1f / %.1f", c.name, t.markHz, t.spaceHz, wantMark, wantSpace);
        CHECK(t.framingErrors <= 6, "%s: %llu framing errors", c.name, (unsigned long long)t.framingErrors);
        CHECK(t.quality > 0.2f, "%s: quality %.2f", c.name, t.quality);
    }
    // noise alone: no lock, no text
    {
        SynthConfig sc;
        auto dec = makeRttyDecoder();
        std::vector<float> buf(800);
        Noise nz;
        for (int i = 0; i < 100; i++) {
            for (float& v : buf) v = 0.2f * nz.next();
            dec->feedAudio(buf.data(), buf.size());
        }
        HfdigRttyTelemetry t;
        dec->telemetry(t);
        CHECK(t.text.empty() && t.state == 0, "noise: state %d, %zu characters", t.state, t.text.size());
    }
    // unshift on space: "1 A" sent as figures, space, letters without LTRS must come out as "1 A" only with the option
    {
        auto dec = makeRttyDecoder();
        dec->setUnshiftOnSpace(true);
        CHECK(dec->unshiftOnSpace() && !dec->reverse() && dec->baudIndex() == 0 && dec->shiftIndex() == 0, "settings");
        dec->setBaudIndex(2); dec->setShiftIndex(4);
        CHECK(dec->baudIndex() == 2 && dec->shiftIndex() == 4, "settings 2");
    }

    {   // "Listen": the same samples into two receivers, one listening (silent, through the tap): the same text, 8000 audio samples a second
        const double rate = 1e6, secs = 12;
        SynthConfig sc;
        sc.mode = 27; sc.snrDb = 20; sc.modeOpt[0] = 0;
        auto syn = makeModeSynth(27, sc, rate);
        HfdigReceiver off, on;
        size_t heard = 0;
        bool inRange = true;
        for (HfdigReceiver* r : {&off, &on}) { r->setSilent(true); r->setDecoders(1); r->configure(rate); r->setSignalOffset(-hfdigTuning().tuneOffsetHz); }
        CHECK(!off.listening(), "Listen should be off by default");
        on.setListen(true);
        on.setListenTap([&](const float* x, size_t n) { heard += n; for (size_t i = 0; i < n; i++) inRange &= x[i] >= -1.f && x[i] <= 1.f; });
        std::vector<cf32> v(100000);
        for (int k = 0; k < (int)std::lround(secs * rate / (double)v.size()); k++) {
            syn->generate(v.data(), v.size());
            off.feed(v.data(), v.size());
            on.feed(v.data(), v.size());
        }
        HfdigTelemetry a, b;
        off.telemetry(a, 0); on.telemetry(b, 0);
        printf("listen: %zu audio samples in %.0f s, text %s (%zu characters)\n", heard, secs, a.rtty.text == b.rtty.text ? "the same" : "DIFFERENT", b.rtty.text.size());
        CHECK(on.listening() && std::fabs((double)heard - secs * 8000) < 400 && inRange, "listen audio: %zu samples", heard);
        CHECK(!a.rtty.text.empty() && a.rtty.text == b.rtty.text && a.rtty.chars == b.rtty.chars, "text with listen \"%s\" vs without \"%s\"", b.rtty.text.c_str(), a.rtty.text.c_str());
    }

    // through the engine
    Engine e;
    e.hfdig().setSilent(true);
    const ModeTuning mt = hfdigTuning();
    DeviceInfo dev;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6;
    t.bandwidthMhz = mt.bandwidthMhz;
    t.sampleRate = mt.sampleRate;
    t.synth.mode = 27;
    t.synth.snrDb = 20;
    t.synth.modeOpt[0] = 0;
    FileOptions fo;
    e.setStandard(27);
    CHECK(e.start(dev, t, fo), "engine start");
    RxTelemetry rx;
    uint64_t seq = 0;
    const auto t0 = std::chrono::steady_clock::now();
    bool got = false;
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 40.0) {
        if (e.latestRx(rx, seq)) {
            seq = rx.seq;
            if (rx.hfdig.rtty.text.find("CQ CQ DE ONAIR TEST 0123456789 1/2 -.:? THE QUICK BROWN FOX\n") != std::string::npos) { got = true; break; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    e.stop();
    const HfdigRttyTelemetry& r = rx.hfdig.rtty;
    printf("engine: %s after %.1f s: mark %.1f space %.1f, chars %llu, errors %llu\n  \"%s\"\n", got ? "text arrived" : "NO TEXT",
           std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), r.markHz, r.spaceHz, (unsigned long long)r.chars,
           (unsigned long long)r.framingErrors, r.text.c_str());
    CHECK(got, "no RTTY text through the engine");
    CHECK(std::fabs(r.markHz - 2125) < 10 && std::fabs(r.spaceHz - 2295) < 10, "tones %.1f / %.1f", r.markHz, r.spaceHz);
    pairDecoder();
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
