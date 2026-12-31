// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Pulsar folding on simulated filter bank data: detection of a dispersed pulse train in noise, the dispersion measure and period found, several pulsars
// (periods from 33 ms to 1.3 s), a weak case that must NOT be reported, noise alone, a wrong nominal period inside the search range, the FFT front end on a
// tone (channel order), and the radiometer arithmetic. Simulated only: no pulsar recording was available, and an ordinary SDR antenna sees none of these.
#include "dect2/hamsci/hamsci_dsp.h"
#include "dect2/hamsci/hamsci_rx.h"
#include "dect2/hamsci/hamsci_gen.h"
#include "dect2/source/source.h"
#include "dect2/engine/mode_synth.h"
#include <chrono>
#include <thread>
#include "../common/cpu_time.h"
#include "hamsci_testutil.h"
using namespace dect2::hamsci;

static PulsarResult fold(const PulsarConfig& c, const std::vector<float>& rows) {
    PulsarFolder f(c);
    const int C = f.config().channels;
    for (size_t r = 0; r + (size_t)C <= rows.size(); r += (size_t)C) f.pushRow(&rows[r]);
    return f.search();
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    PulsarConfig c;
    c.centreHz = 408e6; c.rateHz = 2.4e6; c.channels = 64; c.sampleSec = 0.5e-3; c.bins = 64;
    c.periodS = 0.714520; c.dm = 26.76; c.dmSpan = 4.0; c.dmSteps = 9; c.periodRelSpan = 2e-4; c.periodSteps = 21;
    PulsarFolder probe(c);
    c = probe.config();   // the effective sample time
    // 1. B0329+54 like: 120 s, per channel per row S/N 0.4 (invisible in one row), 3 % duty
    {
        auto rows = pulsarRenderRows(c, 120, 0.4, 5, 0.006);
        PulsarResult r = fold(c, rows);
        std::printf("pulsar B0329 like: S/N %.1f, DM %.2f (true 26.76), period %.6f (true 0.714520), duty %.3f\n", r.snr, r.dm, r.periodS, r.dutyCycle);
        CHECK(r.ok, "not detected, S/N %.1f", r.snr);
        CHECK(std::fabs(r.dm - 26.76) <= 1.5, "DM %.2f", r.dm);
        CHECK(std::fabs(r.periodS - 0.714520) < 0.714520 * 4e-5, "period %.7f", r.periodS);
        CHECK(r.profile.size() == 64, "profile size");
    }
    // 2. a wrong nominal period by 1e-4 (inside the search range) is found
    {
        PulsarConfig c2 = c;
        c2.periodS = 0.714520 * (1.0 + 1.2e-4);
        auto rows = pulsarRenderRows(c2, 120, 0.4, 6, 0.006, -1, 0.714520);
        PulsarResult r = fold(c2, rows);
        CHECK(r.ok && std::fabs(r.periodS - 0.714520) < 0.714520 * 4e-5, "offset period: ok %d period %.7f", r.ok, r.periodS);
    }
    // 3. other pulsars, periods from the table (nominal period, DM)
    int n = 0;
    const PulsarTarget* t = pulsarTargets(n);
    for (int i : {0, 1, 2, 7}) {
        PulsarConfig c3 = c;
        c3.periodS = t[i].periodS; c3.dm = t[i].dm;
        c3.sampleSec = t[i].periodS < 0.1 ? 0.25e-3 : 0.5e-3;
        PulsarFolder pf(c3);
        c3 = pf.config();
        auto rows = pulsarRenderRows(c3, t[i].periodS < 0.1 ? 60 : 120, 0.5, 10 + (uint32_t)i, 0.01);
        PulsarResult r = fold(c3, rows);
        std::printf("pulsar %-16s S/N %.1f DM %.2f (%.2f) period %.7f (%.7f)\n", t[i].name, r.snr, r.dm, t[i].dm, r.periodS, t[i].periodS);
        CHECK(r.ok && std::fabs(r.periodS - t[i].periodS) < t[i].periodS * 8e-5, "%s: ok %d S/N %.1f period %.7f", t[i].name, r.ok, r.snr, r.periodS);
    }
    // 4. too weak: must not be reported
    {
        auto rows = pulsarRenderRows(c, 120, 0.02, 7, 0.006);
        PulsarResult r = fold(c, rows);
        std::printf("pulsar too weak (S/N 0.02 per channel row): reported S/N %.1f ok=%d\n", r.snr, r.ok);
        CHECK(!r.ok, "a pulsar too weak to see was reported (S/N %.1f)", r.snr);
    }
    // 5. noise alone, several seeds: no detection
    {
        int falses = 0;
        double worst = 0;
        for (uint32_t seed = 1; seed <= 6; seed++) {
            auto rows = pulsarRenderRows(c, 100, 0.0, 100 + seed, 0.03);
            PulsarResult r = fold(c, rows);
            worst = std::max(worst, r.snr);
            if (r.ok) falses++;
        }
        std::printf("pulsar noise alone: worst S/N over 6 records and %d trials each: %.1f\n", c.dmSteps * c.periodSteps, worst);
        CHECK(falses == 0, "noise alone: %d false detections", falses);
    }
    // 6. the front end: a tone at +300 kHz of a 2.4 Msps input lands in channel 40 of 64, and the output rate is right
    {
        PulsarConfig c4 = c;
        PulsarFolder pf(c4);
        const double rate = c4.rateHz;
        std::vector<std::complex<float>> x((size_t)(0.1 * rate));
        for (size_t i = 0; i < x.size(); i++) x[i] = std::complex<float>((float)std::cos(2 * 3.14159265 * 300e3 * (double)i / rate), (float)std::sin(2 * 3.14159265 * 300e3 * (double)i / rate));
        pf.feed(x.data(), x.size());
        const size_t rowsN = pf.rowsIn();
        CHECK(std::fabs((double)rowsN * pf.config().sampleSec - 0.1) < 0.002, "rows %zu x %.6f s", rowsN, pf.config().sampleSec);
    }
    // 7. radiometer arithmetic: B0329+54, 1.5 Jy, 2.4 MHz, Tsys 80 K, 1 h, 3 % duty, S/N 5
    {
        const double a = pulsarRequiredAreaM2(1.5, 2.4e6, 80, 3600, 0.03, 5, 2);
        std::printf("radiometer: B0329+54 needs about %.2f m^2 effective area (1 h, 2.4 MHz, 80 K, S/N 5); a dipole at 408 MHz has about 0.12 m^2\n", a);
        CHECK(a > 0.5 && a < 2.0, "area %.1f m^2", a);
        CHECK(pulsarRequiredAreaM2(1.5, 2.4e6, 80, 4 * 3600, 0.03, 5, 2) < a * 0.55, "four times the time must halve the area");
        CHECK(std::fabs(pulsarDelaySec(26.76, 407.0, 409.0) - 4.148808e3 * 26.76 * (1 / (407.0 * 407.0) - 1 / (409.0 * 409.0))) < 1e-12, "dispersion delay");
    }
    // 8. #1125: a long record costs no more per second than a short one (each row moved the whole store once it was full, after 131 s here)
    {
        PulsarFolder f(c);
        const int C = f.config().channels;
        const std::vector<float> rows = pulsarRenderRows(c, 20, 0.0, 77);
        const size_t R = rows.size() / (size_t)C;
        auto push = [&](int times, size_t part = 1) { const double t0 = processCpuSecs(); for (int k = 0; k < times; k++) for (size_t r = 0; r < R / part; r++) f.pushRow(&rows[r * (size_t)C]); return processCpuSecs() - t0; };
        const double early = push(5);
        push(2);          // 140 s: past what the store held
        const double late = push(1, 8) * 40;
        std::printf("pulsar cost of 100 s: %.3f s at the start, %.3f s after 140 s\n", early, late);
        CHECK(late < 4 * early + 0.5, "rows cost %.2f s per 100 s after 140 s, %.2f s at the start", late, early);
        CHECK(std::fabs(f.observedSec() - 142.5) < 0.1, "observed %.1f s", f.observedSec());
    }
    // 9. #1125: an hour of a pulsar far too weak for two minutes is found, with its period
    {
        PulsarConfig c9 = c;
        c9.channels = 8; c9.sampleSec = 2e-3;
        PulsarFolder f(c9);
        c9 = f.config();
        const double P = c9.periodS * (1 + 0.7e-4);
        PulsarResult two;
        for (int part = 0; part < 30; part++) {   // a part is a whole number of periods, so the pulses go on across its edge
            const size_t want = (size_t)std::llround(168 * P / c9.sampleSec);
            const std::vector<float> rows = pulsarRenderRows(c9, 168 * P + 1, 0.03, 900 + (uint32_t)part, 0.03, -1, P);
            for (size_t r = 0; r < want; r++) f.pushRow(&rows[r * 8]);
            if (part == 0) two = f.search();
        }
        const double t0 = processCpuSecs();
        const PulsarResult r = f.search();
        std::printf("pulsar weak: S/N %.1f after 2 min, %.1f after %.0f min, period %.7f (true %.7f), search %.2f s\n", two.snr, r.snr, r.observedSec / 60, r.periodS, P, processCpuSecs() - t0);
        CHECK(!two.ok, "found after two minutes already, S/N %.1f", two.snr);
        CHECK(r.ok && std::fabs(r.periodS - P) < P * 6e-6, "after an hour: ok %d S/N %.1f period %.7f", r.ok, r.snr, r.periodS);
    }
    // 10. #1125: a receiver whose level wanders, impulses, lost samples (zeros) and a pulse in a few channels only are no pulsar
    {
        const char* what[4] = {"wandering level", "impulses", "lost samples", "a few channels"};
        for (int kind = 0; kind < 4; kind++) {
            int falses = 0; double worst = 0;
            for (uint32_t seed = 1; seed <= 6; seed++) {
                std::vector<float> rows = pulsarRenderRows(c, 110, 0.0, 300 + seed);
                const size_t C = (size_t)c.channels, R = rows.size() / C;
                TRng rng(seed + 40);
                double wander = 0, slow = 0;
                for (size_t r = 0; r < R; r++) {
                    float* p = &rows[r * C];
                    if (kind == 0) {   // red noise: a random walk pulled back over about a second
                        wander += 0.002 * rng.gauss() - wander * c.sampleSec / 1.0; slow += (wander - slow) * c.sampleSec / 0.03;
                        for (size_t k = 0; k < C; k++) p[k] *= (float)(1 + slow);
                    } else if (kind == 1) { if (rng.uni() < c.sampleSec / 5) for (size_t j = 0; j < 20 && r + j < R; j++) for (size_t k = 0; k < C; k++) p[j * C + k] += 3.f; }
                    else if (kind == 2) { if (rng.uni() < c.sampleSec / 3) for (size_t j = 0; j < 200 && r + j < R; j++) for (size_t k = 0; k < C; k++) p[j * C + k] = 0.f; }
                    else if (std::fmod((double)r * c.sampleSec, c.periodS) < 0.03) for (size_t k = 3; k < 6; k++) p[k] += 0.1f;
                }
                const PulsarResult r = fold(c, rows);
                worst = std::max(worst, r.snr);
                if (r.ok) falses++;
            }
            std::printf("pulsar %s: worst S/N %.1f, %d of 6 reported\n", what[kind], worst, falses);
            CHECK(falses == 0, "%s: %d of 6 records reported as a pulsar, S/N up to %.1f", what[kind], falses, worst);
        }
    }
    // 11. a pulsar is still found when a tenth of the samples come as zeros
    {
        std::vector<float> rows = pulsarRenderRows(c, 120, 0.4, 5, 0.006);
        const size_t C = (size_t)c.channels, R = rows.size() / C;
        for (size_t r = 0; r < R; r++) if ((r / 200) % 10 == 3) std::fill(&rows[r * C], &rows[r * C] + C, 0.f);
        const PulsarResult r = fold(c, rows);
        CHECK(r.ok && std::fabs(r.periodS - 0.714520) < 0.714520 * 4e-5, "with gaps: ok %d S/N %.1f period %.7f", r.ok, r.snr, r.periodS);
    }
    // 12. #1125: Clear starts the observation again
    {
        dect2::HamsciReceiver rx(dect2::kHsPulsar);
        rx.setCenterHz(408.1e6);
        rx.configure(1.0e6);
        std::vector<std::complex<float>> x(100000);
        TRng rng(3);
        for (auto& v : x) v = std::complex<float>((float)rng.gauss(), (float)rng.gauss());
        for (int k = 0; k < 30; k++) rx.feed(x.data(), x.size());
        dect2::HamsciTelemetry t;
        rx.telemetry(t, 0);
        const double before = t.pulsarObservedSec;
        rx.clearResults();
        for (int k = 0; k < 10; k++) rx.feed(x.data(), x.size());
        rx.telemetry(t, 0);
        const double after = t.pulsarObservedSec;
        CHECK(before > 2 && after < 1.2, "observed %.1f s before Clear and %.1f s a second after it", before, after);
    }
    // 13. the first search needs its 8 parts: the built-in test signal is found within the 29 s the QA sweep sends, and a long period is searched
    // as soon as it has them, not at a later round
    {
        // until the worker is done: a little silence each time makes a new report
        auto settled = [](dect2::HamsciReceiver& rx, double rate, int rounds) {
            const std::vector<std::complex<float>> gap((size_t)(0.26 * rate));
            dect2::HamsciTelemetry t;
            for (int i = 0; i < rounds; i++) {
                rx.telemetry(t, 0);
                if (!t.pulsarSearching && i > 0) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                rx.feed(gap.data(), gap.size());
            }
            rx.telemetry(t, 0);
            return t;
        };
        dect2::SynthConfig sc;
        auto synth = dect2::makeHamsciSynth(sc, 2.4e6, dect2::kHsPulsar);
        dect2::HamsciReceiver rx(dect2::kHsPulsar);
        rx.setCenterHz(408e6);
        rx.configure(2.4e6);
        std::vector<std::complex<float>> x(240000);
        for (int k = 0; k < 292; k++) { synth->generate(x.data(), x.size()); rx.feed(x.data(), x.size()); }
        const dect2::HamsciTelemetry t = settled(rx, 2.4e6, 16);   // stays short of 35 s, when the second search would come
        std::printf("pulsar test signal, 29 s: S/N %.1f ok=%d\n", t.pulsar.snr, t.pulsar.ok);
        CHECK(t.pulsar.ok && t.pulsarObservedSec < 34, "the test signal in 29 s: ok %d S/N %.1f, %.1f s observed", t.pulsar.ok, t.pulsar.snr, t.pulsarObservedSec);
        dect2::HamsciReceiver slow(dect2::kHsPulsar);
        slow.setCenterHz(408e6);
        slow.configure(1.0e6);
        slow.setPulsarTarget(3.0, 26.76, 1.0);
        x.resize(100000);
        TRng rng(4);
        for (auto& v : x) v = std::complex<float>((float)rng.gauss(), (float)rng.gauss());
        for (int k = 0; k < 430; k++) slow.feed(x.data(), x.size());
        const dect2::HamsciTelemetry u = settled(slow, 1.0e6, 4);
        CHECK(!u.pulsar.profile.empty(), "a 3 s period: no search after %.0f s", u.pulsarObservedSec);
    }
    // 14. weak pulsars in the 20 s of the first search, where version 5.8 found 31 of 40 and dividing by the scatter of 10 parts found 7; the same records
    // without the pulsar, and with a level that wanders, are not reported
    {
        int found = 0, noise = 0, wandering = 0;
        double worst = 0;
        for (uint32_t seed = 1; seed <= 40; seed++) {
            const size_t C = (size_t)c.channels;
            TRng rng(seed + 90000);
            const size_t skip = (size_t)(rng.uni() * c.periodS / c.sampleSec) * C;   // the pulse is anywhere in the period, so on the edge of two bins too
            for (int kind = 0; kind < 3; kind++) {
                std::vector<float> rows = pulsarRenderRows(c, 20.72, kind == 0 ? 0.022 : 0.0, 7000 + seed, 0.03);
                rows.erase(rows.begin(), rows.begin() + (long)skip);
                double wander = 0, slow = 0;
                if (kind == 2) for (size_t r = 0; r < rows.size() / C; r++) {
                    wander += 0.002 * rng.gauss() - wander * c.sampleSec / 1.0; slow += (wander - slow) * c.sampleSec / 0.03;
                    for (size_t k = 0; k < C; k++) rows[r * C + k] *= (float)(1 + slow);
                }
                const PulsarResult r = fold(c, rows);
                if (kind == 0) { found += r.ok; continue; }
                (kind == 1 ? noise : wandering) += r.ok;
                worst = std::max(worst, r.snr);
            }
        }
        std::printf("pulsar weak, 20 s: %d of 40 found; without it %d, with a wandering level %d reported, worst S/N %.1f\n", found, noise, wandering, worst);
        CHECK(found >= 34, "weak pulsars in 20 s: %d of 40 found", found);
        CHECK(noise == 0 && wandering == 0, "reported without a pulsar: %d in noise, %d with a wandering level", noise, wandering);
    }
    // 15. a strong pulsar that scintillation or a filter's slope makes uneven across the band is found at any strength, and its S/N grows with it; a pulse at the
    // period in one half only is not reported, however strong
    {
        const size_t C = (size_t)c.channels;
        for (int upperWeak = 0; upperWeak < 2; upperWeak++) {
            double last = 0;
            for (const double amp : {0.05, 0.1, 0.4}) {
                std::vector<float> rows = pulsarRenderRows(c, 120, amp, 9100, 0.03);
                const std::vector<float> weak = pulsarRenderRows(c, 120, amp * 0.33, 9100, 0.03);   // the same noise
                for (size_t i = 0; i < rows.size(); i++) if ((i % C >= C / 2) == (upperWeak == 1)) rows[i] = weak[i];
                const PulsarResult r = fold(c, rows);
                std::printf("pulsar uneven, %s half at a third, amplitude %.2f: S/N %.1f\n", upperWeak ? "upper" : "lower", amp, r.snr);
                CHECK(r.ok && r.snr > last * 1.3, "uneven band, amplitude %.2f: S/N %.1f after %.1f", amp, r.snr, last);
                last = r.snr;
            }
        }
        int half = 0; double worst = 0;
        for (uint32_t seed = 1; seed <= 24; seed++) {
            std::vector<float> rows = pulsarRenderRows(c, 40, 0.0, 9200 + seed, 0.03);
            const std::vector<float> on = pulsarRenderRows(c, 40, seed % 3 == 0 ? 0.05 : seed % 3 == 1 ? 0.2 : 1.0, 9200 + seed, 0.03);
            for (size_t i = 0; i < rows.size(); i++) if ((i % C >= C / 2) == (seed % 2 == 1)) rows[i] = on[i];
            const PulsarResult r = fold(c, rows);
            half += r.ok; worst = std::max(worst, r.snr);
        }
        std::printf("pulsar in one half only: %d of 24 reported, worst S/N %.1f\n", half, worst);
        CHECK(half == 0, "a pulse in one half of the band: %d of 24 reported", half);
    }
    std::printf(g_fails ? "pulsar: %d failures\n" : "pulsar: all passed\n", g_fails);
    return g_fails ? 1 : 0;
}
