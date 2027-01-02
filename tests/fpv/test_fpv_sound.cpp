// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sound of the FPV video receiver: the level of a tone of known deviation on three subcarriers (6.5, 6.0 and an odd one), changing between
// them while it runs, the same samples whatever the size of the blocks, and a sample that is not a number: the sound comes back after it.
#include "dect2/common/stable_random.h"
#include "dect2/fpv/fpv_gen.h"
#include "dect2/fpv/fpv_live.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {

constexpr double kRate = 20e6;
struct Sub { double hz, tone; };
const Sub kSubs[3] = {{6.5e6, 1000}, {6.0e6, 2000}, {6.25e6, 3000}};

// The generator's picture with one of the subcarriers (25 kHz of deviation, half of the receiver's full scale) and noise; only one, as the picture and
// three of them would pass the +-10 MHz the capture holds. A subcarrier added to the video of an FM transmitter is a small phase modulation of the transmitted signal, so it can be put on afterwards.
struct Source {
    FpvGenerator gen;
    std::mt19937_64 rng{7};
    dect2::normal_distribution<float> nd{0.f, 1.f};
    double tone = 0, ph = 0;
    Sub on = kSubs[0];
    static FpvGenConfig config() { FpvGenConfig g; g.sound = 0; g.cnrDb = 100; return g; }
    Source() : gen(config()) {}
    void make(cf32* o, size_t n) {
        gen.generate(o, n);
        const float sg = (float)std::sqrt(0.09 / std::pow(10.0, 2.5) * (kRate / 17e6) / 2);   // 25 dB in 17 MHz
        for (size_t i = 0; i < n; i++) {
            tone = std::fmod(tone + 2 * M_PI * on.tone / kRate, 2 * M_PI);
            ph = std::fmod(ph + 2 * M_PI * (on.hz + 25e3 * std::sin(tone)) / kRate, 2 * M_PI);
            const double p = 0.96e6 / on.hz * std::sin(ph);
            const float a = nd(rng), b = nd(rng);
            o[i] = o[i] * cf32((float)std::cos(p), (float)std::sin(p)) + cf32(sg * a, sg * b);
        }
    }
};

// level (dB, a full-scale constant is 0) and the share of `hz` in the power of the last `ms` milliseconds
void measure(const std::vector<float>& a, int ms, double hz, double& levelDb, double& share) {
    const size_t n = std::min(a.size(), (size_t)ms * 48), from = a.size() - n;
    double re = 0, im = 0, tot = 1e-12;
    for (size_t i = 0; i < n; i++) { const double p = 2 * M_PI * hz * (double)i / 48000.0, v = a[from + i]; re += v * std::cos(p); im += v * std::sin(p); tot += v * v; }
    levelDb = 10 * std::log10(tot / (double)std::max<size_t>(n, 1));
    share = 2 * (re * re + im * im) / (double)std::max<size_t>(n, 1) / tot;
}

} // namespace

int main() {
    const size_t kBlock = 20000;   // 1 ms
    {
        Source src;
        FpvReceiver rx;
        std::vector<float> a;
        rx.setSilent(true);
        rx.configure(kRate);
        rx.setCenterHz(5806e6);
        rx.setAudio(true);
        rx.setAudioTap([&](const float* m, size_t n) { a.insert(a.end(), m, m + n); });
        std::vector<cf32> buf(kBlock);
        auto feed = [&](int ms, float spoil) {
            for (int i = 0; i < ms; i++) {
                src.make(buf.data(), buf.size());
                if (i == 0 && spoil != 0.f) buf[kBlock / 2] = cf32(spoil, 0.1f);
                rx.feed(buf.data(), buf.size());
            }
        };
        auto check = [&](const char* what, const Sub& s) {
            double lev = 0, share = 0;
            measure(a, 100, s.tone, lev, share);
            printf("%s: level %.2f dB, %.1f %% of the power in the tone of %.0f Hz\n", what, lev, 100 * share, s.tone);
            CHECK(std::fabs(lev + 9.03) < 0.4, "%s: level %.2f dB, -9.03 sent", what, lev);
            CHECK(share > 0.9, "%s: only %.0f %% of the power in the tone", what, 100 * share);
        };
        for (int m = 0; m < 3; m++) {
            src.on = kSubs[m];
            rx.setAudioSubcarrier(kSubs[m].hz);
            feed(m == 0 ? 250 : 220, 0.f);   // taken over within 100 ms
            check(m == 0 ? "6.5 MHz" : m == 1 ? "changed to 6.0 MHz" : "changed to 6.25 MHz", kSubs[m]);
        }
        feed(200, std::numeric_limits<float>::quiet_NaN());
        check("after a sample that is not a number", kSubs[2]);
        feed(200, std::numeric_limits<float>::infinity());
        check("after an infinite sample", kSubs[2]);
    }
    // the same signal in blocks of other sizes
    {
        Source src;
        std::vector<cf32> x((size_t)(0.2 * kRate));
        src.make(x.data(), x.size());
        std::vector<float> first;
        for (size_t block : {(size_t)4096, (size_t)1000000, (size_t)1}) {
            std::vector<float> a;
            FpvReceiver rx;
            rx.setSilent(true);
            rx.configure(kRate);
            rx.setCenterHz(5806e6);
            rx.setAudio(true);
            rx.setAudioSubcarrier(6.5e6);
            rx.setAudioTap([&](const float* m, size_t n) { a.insert(a.end(), m, m + n); });
            for (size_t done = 0; done < x.size();) {
                // single samples for 5 ms in the second half, the rest of that run in odd blocks (a whole run of them takes long)
                const size_t want = block > 1 ? block : done >= x.size() * 3 / 4 && done < x.size() * 3 / 4 + 100000 ? 1 : 3001;
                const size_t n = std::min(want, x.size() - done);
                rx.feed(x.data() + done, n);
                done += n;
            }
            if (first.empty()) { first = a; continue; }
            CHECK(a.size() == first.size(), "blocks of %zu: %zu samples, not %zu", block, a.size(), first.size());
            float worst = 0;
            for (size_t i = 48 * 110; i < std::min(a.size(), first.size()); i++) worst = std::max(worst, std::fabs(a[i] - first[i]));
            CHECK(worst < 1e-5f, "blocks of %zu: the sound differs by %g", block, worst);
        }
        CHECK(first.size() > 9000, "blocks: %zu samples of sound", first.size());
    }
    return testSummary("fpv sound");
}
