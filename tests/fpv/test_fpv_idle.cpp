// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The FPV video receiver on a channel with nobody on it: noise costs a small part of the processor time of a picture, a picture that starts after the
// noise comes at once (a weak one too), and samples that are not a number do not spoil the noise floor.
#include "dect2/fpv/fpv_gen.h"
#include "dect2/fpv/fpv_live.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"
#include "../common/cpu_time.h"

namespace {

constexpr double kFs = 20e6;
constexpr size_t kBlock = 65536;
typedef std::vector<cf32> Iq;

float noiseAmp(double cnrDb) { return (float)std::sqrt(0.09 / std::pow(10.0, cnrDb / 10) * kFs / 17e6 / 2); }   // that of FpvGenerator, per axis

Iq noise(double secs, float amp, unsigned seed) {
    Iq x((size_t)(secs * kFs));
    std::mt19937 r(seed);
    dect2::normal_distribution<float> nd(0, amp);
    for (cf32& v : x) { const float a = nd(r), b = nd(r); v = cf32(a, b); }
    return x;
}

Iq picture(double secs, double cnrDb, double cfoHz, double skipSec, uint64_t seed) {   // it starts skipSec into the frame
    FpvGenConfig g;
    g.rate = kFs; g.cnrDb = cnrDb; g.cfoHz = cfoHz; g.seed = seed;
    FpvGenerator gen(g);
    const size_t skip = (size_t)(skipSec * kFs);
    Iq x(skip + (size_t)(secs * kFs));
    gen.generate(x.data(), x.size());
    x.erase(x.begin(), x.begin() + (long)skip);
    return x;
}

struct Rx {
    FpvReceiver rx;
    FpvTelemetry t;
    uint64_t seq = 0, fseq = 0;
    int pictures = 0;
    size_t samples = 0, sound = 0;
    bool soundOk = true;
    explicit Rx(bool audio) {
        rx.setSilent(true);
        rx.configure(kFs);
        rx.setCenterHz(5806e6);
        rx.setAudio(audio);
        rx.setAudioTap([this](const float* m, size_t n) { sound += n; for (size_t i = 0; i < n; i++) soundOk &= std::isfinite(m[i]); });
    }
    double feed(const Iq& x, size_t block = kBlock) {   // seconds from the start of x to its first picture, -1: none
        double first = -1;
        for (size_t d = 0; d < x.size();) {
            const size_t k = std::min(block, x.size() - d);
            rx.feed(x.data() + d, k);
            d += k; samples += k;
            if (rx.telemetry(t, seq)) seq = t.seq;
            while (rx.frame(fseq)) { pictures++; if (first < 0) first = (double)d / kFs; }
        }
        return first;
    }
};

void processorTime() {
    const Iq pic = picture(0.5, 30, 0, 0, 1), empty = noise(0.25, noiseAmp(10), 2);
    Rx a(true), b(true);
    double t0 = threadCpuSecs();
    a.feed(pic);
    const double tPic = (threadCpuSecs() - t0) / 0.5;
    b.feed(empty);              // the first moments after a retune are decoded in any case
    t0 = threadCpuSecs();
    for (int i = 0; i < 12; i++) b.feed(empty);
    const double tNoise = (threadCpuSecs() - t0) / 3.0;
    printf("processor time per second of signal: picture %.4f s, noise %.4f s (1/%.0f)\n", tPic, tNoise, tPic / std::max(1e-9, tNoise));
    CHECK(a.pictures >= 5, "only %d pictures from a clean signal", a.pictures);
    CHECK(b.pictures == 0 && b.t.state == 0, "noise gave %d pictures, state %d", b.pictures, b.t.state);
    CHECK(tNoise < tPic / 20, "noise needs %.4f of the time of a picture", tNoise / tPic);
    const double want = (double)b.samples / kFs * 48000;
    CHECK(std::fabs((double)b.sound - want) < 0.01 * want, "%.0f sound samples on noise, %.0f are due", (double)b.sound, want);
}

void startAfterNoise() {
    // 1.3 s of noise: longer than the picture decoder needs without lines to turn to the other end of the swing
    for (int i = 0; i < 2; i++) {
        Rx r(true);
        r.feed(noise(1.3 + 0.004 * i, noiseAmp(3), 20 + (unsigned)i));
        const int before = r.pictures;
        const double first = r.feed(picture(0.5, 3, 2e6, 0.013 * i, 5 + (uint64_t)i));
        printf("weak picture after noise #%d: first after %.0f ms, %d pictures\n", i, 1e3 * first, r.pictures);
        CHECK(before == 0, "%d pictures in noise", before);
        CHECK(first > 0 && first < 0.4 && r.pictures >= 3, "a picture of 3 dB after noise: first after %.0f ms, %d pictures", 1e3 * first, r.pictures);
    }
    Rx r(false);
    r.feed(noise(0.3, noiseAmp(25), 30));
    const double first = r.feed(picture(0.3, 25, 0, 0.007, 7));
    CHECK(first > 0 && first < 0.15, "a clean picture after noise: first after %.0f ms", 1e3 * first);
}

void notANumber() {
    Iq x = noise(0.35, 0.03f, 40);
    Rx r(true);
    r.feed(x);
    const double before = r.t.noiseFloorDb;
    // the spectrum takes 1024 samples now and then: one bad sample in every 1000 for 10 ms, so that at least one of those stretches has one
    for (size_t i = 0; i < 200; i++) x[x.size() / 3 + i * 1000] = cf32(std::numeric_limits<float>::quiet_NaN(), 0);
    r.feed(x);
    printf("noise floor %.1f dB, %.1f dB after samples that are not a number\n", before, (double)r.t.noiseFloorDb);
    CHECK(std::fabs(r.t.noiseFloorDb - before) < 1, "the noise floor went from %.1f to %.1f dB", before, (double)r.t.noiseFloorDb);
    CHECK(r.soundOk, "the sound has samples that are not a number");
}

void blockSizes() {   // what comes out does not depend on how the samples are handed over
    Iq x = noise(0.2, noiseAmp(20), 50);
    const Iq p = picture(0.25, 20, 0, 0, 9);
    x.insert(x.end(), p.begin(), p.end());
    std::vector<float> sound[3];
    std::vector<uint8_t> last[3];
    int i = 0;
    for (size_t block : {(size_t)777, kBlock, (size_t)1000000}) {
        FpvReceiver rx;
        rx.setSilent(true);
        rx.configure(kFs);
        rx.setCenterHz(5806e6);
        rx.setAudio(true);
        rx.setAudioTap([&](const float* m, size_t n) { sound[i].insert(sound[i].end(), m, m + n); });
        for (size_t d = 0; d < x.size(); d += block) rx.feed(x.data() + d, std::min(block, x.size() - d));
        uint64_t seq = 0;
        while (auto f = rx.frame(seq)) last[i] = f->rgba;      // the newest picture; a large block brings several at once
        CHECK(!last[i].empty() && !sound[i].empty(), "blocks of %d: no picture or no sound", (int)block);
        CHECK(last[i] == last[0] && sound[i] == sound[0], "blocks of %d give another picture or sound", (int)block);
        i++;
    }
}

} // namespace

int main() {
    processorTime();
    startAfterNoise();
    notANumber();
    blockSizes();
    return testSummary("fpv idle");
}
