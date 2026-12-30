// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTR hop follower: what must not stop it or change its results. Block sizes, retunes, steady carriers, a step of the gain, dropouts, broken samples,
// levels longer than a hop with traffic behind or on top of them, fading carriers.
#include "dect2/dtr/dtr_gen.h"
#include "dect2/dtr/dtr_rx.h"
#include "../../core/src/dtr/dtr_fft.h"
#include <cmath>
#include <complex>
#include <limits>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static const double kFs = 2e6, kCentre = 910e6;
static std::vector<cf32> signal(double secs, double snr = 25) {
    DtrTx a; a.hopset = 6; a.dwellMs = 10; a.guardMs = 0.5;
    DtrGenerator g(kFs, kCentre, {a}, snr); std::vector<cf32> v((size_t)(secs * kFs)); g.generate(v.data(), v.size()); return v;
}
static void setup(DtrReceiver& rx) { rx.configure(kFs); rx.setDialFreqHz(kCentre); }
static DtrTelemetry tel(DtrReceiver& rx) { DtrTelemetry t; rx.telemetry(t, 0); return t; }
static bool same(const DtrTelemetry& a, const DtrTelemetry& b, double dt = 0) {
    if (a.blocksOk != b.blocksOk || a.blocksBad != b.blocksBad || a.map.size() != b.map.size() || a.noiseDb != b.noiseDb) return false;
    for (size_t i = 0; i < a.map.size(); i++)
        if (a.map[i].ch != b.map[i].ch || a.map[i].db != b.map[i].db || a.map[i].durMs != b.map[i].durMs || std::fabs(a.map[i].tSec + dt - b.map[i].tSec) > 1e-5) return false;
    return true;
}
static int after(const DtrTelemetry& t, double sec, int ch = -1) { int n = 0; for (const DtrBurstPt& p : t.map) n += p.tSec >= sec && (ch < 0 || p.ch == ch); return n; }

// Noise alone, 25 dB under a level of 1; a level of its own on one channel, like a transmission without its symbols
static std::vector<cf32> quiet(double secs) { DtrGenerator g(kFs, kCentre, {}, 25); std::vector<cf32> v((size_t)(secs * kFs)); g.generate(v.data(), v.size()); return v; }
static const int kCh = dtrChannelOf(3, 14);
static void level(std::vector<cf32>& x, double t0, double dur, float a = 1, int ch = kCh) {
    const double f = dtrChannelHz(ch) - kCentre;
    for (size_t i = (size_t)(t0 * kFs); i < x.size() && (double)i < (t0 + dur) * kFs; i++) x[i] += std::polar(a, (float)(2 * M_PI * std::fmod(f * (double)i / kFs, 1.0)));
}
static DtrTelemetry run(const std::vector<cf32>& x) { DtrReceiver rx; setup(rx); rx.feed(x.data(), x.size()); return tel(rx); }

int main() {
    for (int n : {64, 128, 256, 512, 1024, 4096, 8192}) {   // the power spectrum against the sum itself, some bins
        dtr::PowerFft f; f.init(n);
        std::vector<float> re((size_t)n), im((size_t)n), pw((size_t)n); unsigned r = 1; double e = 0;
        for (int i = 0; i < n; i++) { r = r * 1664525u + 1013904223u; re[i] = (float)(r >> 16) / 65536.f - 0.5f; r = r * 1664525u + 1013904223u; im[i] = (float)(r >> 16) / 65536.f - 0.5f; e += re[i] * re[i] + im[i] * im[i]; }
        const std::vector<float> a = re, b = im; f.run(re.data(), im.data(), pw.data());
        double worst = 0;
        for (int k = 0; k < n; k += n / 64 + (n > 64)) {
            std::complex<double> s = 0; for (int i = 0; i < n; i++) s += std::complex<double>(a[i], b[i]) * std::polar(1.0, -2 * M_PI * (double)((long long)i * k % n) / n);
            worst = std::max(worst, std::fabs(std::norm(s) - pw[(size_t)f.at(k)]) / e);
        }
        CHECK(worst < 1e-4, "FFT of %d points: error %g", n, worst);
    }
    const std::vector<cf32> v = signal(1.0);
    DtrReceiver whole; setup(whole); whole.feed(v.data(), v.size());
    const DtrTelemetry ref = tel(whole);
    CHECK(ref.blocksOk >= 6, "reference: %d bursts", (int)ref.blocksOk);
    {   // any block sizes
        DtrReceiver rx; setup(rx); unsigned r = 5;
        for (size_t i = 0; i < v.size();) { r = r * 1664525u + 1013904223u; const size_t k = std::min<size_t>(v.size() - i, 1 + (r >> 16) % 3000); rx.feed(v.data() + i, k); i += k; }
        CHECK(same(ref, tel(rx)), "block sizes change the result");
    }
    {   // one receiver through rates and retunes, left in the middle of a frame and of bursts
        DtrReceiver rx; rx.configure(8e6); rx.feed(v.data(), 100001); rx.configure(1e5); rx.feed(v.data(), 5000); rx.configure(1e6); rx.setSignalOffset(2e5); rx.feed(v.data(), 70003);
        rx.setSignalOffset(0); setup(rx); rx.feed(v.data(), 300);
        rx.reset(); rx.feed(v.data(), v.size());
        CHECK(same(ref, tel(rx)), "after rate changes: not like a new receiver");
        rx.setDialFreqHz(920e6); rx.feed(v.data(), 50077); rx.setDialFreqHz(kCentre); rx.clearResults();
        const double t0 = tel(rx).timeSec; rx.feed(v.data(), v.size());
        CHECK(same(ref, tel(rx), t0), "after retunes: not like a new receiver");
        rx.clearResults(); rx.setDialFreqHz(kCentre); CHECK(rx.ready(), "ready");
    }
    const std::vector<cf32> lng = signal(4.0);
    DtrReceiver l; setup(l); l.feed(lng.data(), lng.size()); const DtrTelemetry lt = tel(l);
    {   // a carrier on one channel that comes and stays: rejected once, then it is that channel's floor and stronger bursts there count
        const int ch = dtrChannelOf(3, 14); const double f = dtrChannelHz(ch) - kCentre;
        std::vector<cf32> x = lng;
        for (size_t i = (size_t)(0.5 * kFs); i < x.size(); i++) {
            const double t = (double)i / kFs; const float a = t > 3.0 && std::fmod(t, 0.1) < 0.01 ? 20.f : 1.f;
            x[i] += std::polar(a, (float)(2 * M_PI * std::fmod(f * t, 1.0)));
        }
        DtrReceiver rx; setup(rx); const size_t k = (size_t)(2.99 * kFs);
        rx.feed(x.data(), k); const DtrTelemetry c = tel(rx);
        rx.feed(x.data() + k, x.size() - k); const DtrTelemetry t = tel(rx);
        CHECK(after(t, 2.9, ch) >= 9, "bursts over a steady carrier: %d", after(t, 2.9, ch));
        CHECK(t.hop[5].active && c.blocksBad == 1, "carrier: hopset active %d, rejected %d", (int)t.hop[5].active, (int)c.blocksBad);
    }
    {   // 20 dB more gain: every channel is over its old floor
        std::vector<cf32> x = lng; for (size_t i = (size_t)(0.5 * kFs); i < x.size(); i++) x[i] *= 10.f;
        DtrReceiver rx; setup(rx); rx.feed(x.data(), x.size()); const DtrTelemetry t = tel(rx);
        CHECK(after(t, 2.7) >= after(lt, 2.7) - 1 && after(lt, 2.7) > 5, "after a gain step: %d bursts of %d", after(t, 2.7), after(lt, 2.7));
    }
    {   // nothing at the start, dropouts of 60 ms: no false bursts, the next real one counts
        std::vector<cf32> x = lng;
        for (size_t i = 0; i < x.size(); i++) { const double t = (double)i / kFs; if (t < 0.1003 || std::fmod(t, 0.5) < 0.0601) x[i] = 0; }
        DtrReceiver rx; setup(rx); rx.feed(x.data(), x.size()); const DtrTelemetry t = tel(rx);
        CHECK(t.blocksOk <= lt.blocksOk && t.blocksOk + lt.blocksOk / 4 >= lt.blocksOk && t.blocksBad <= lt.blocksBad + 3, "dropouts: %d bursts of %d, rejected %d", (int)t.blocksOk, (int)lt.blocksOk, (int)t.blocksBad);
    }
    {   // broken samples, alone and in a row
        std::vector<cf32> x = lng; const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
        for (size_t i = 0; i < x.size(); i += 4999) x[i] = i % 3 == 0 ? cf32(nan, 1) : i % 3 == 1 ? cf32(1, -inf) : cf32(3e9f, 1e30f);
        for (size_t i = 0; i < 40000; i++) x[(size_t)(1.0 * kFs) + i] = cf32(nan, inf);
        DtrReceiver rx; setup(rx); rx.feed(x.data(), x.size()); const DtrTelemetry t = tel(rx);
        CHECK(t.blocksOk + 3 >= lt.blocksOk && t.blocksOk <= lt.blocksOk && std::isfinite(t.noiseDb), "broken samples: %d bursts of %d", (int)t.blocksOk, (int)lt.blocksOk);
    }
    {   // a reset in the middle of a burst
        std::vector<cf32> x = quiet(0.2); level(x, 0.1, 1);
        std::vector<cf32> y = quiet(1.0); for (double t = 0.3; t < 0.9; t += 0.1) level(y, t, 0.02);
        DtrReceiver rx; setup(rx); rx.feed(x.data(), x.size()); rx.reset(); rx.feed(y.data(), y.size());
        const DtrTelemetry f = run(y);
        CHECK(f.blocksOk >= 6 && same(f, tel(rx)), "reset in a burst: %d bursts, a new receiver %d", (int)tel(rx).blocksOk, (int)f.blocksOk);
    }
    {   // a reset after a long level that a neighbour's spill cut at 1.93 s, then bursts around the same time
        std::vector<cf32> x = quiet(1.99); level(x, 0.01, 2, 1.8f); level(x, 1.93, 0.0005, 18, kCh + 1);
        std::vector<cf32> y = quiet(2.6); for (double t : {1.97, 2.1705, 2.371}) level(y, t, 0.2);
        DtrReceiver rx; setup(rx); rx.feed(x.data(), x.size()); rx.reset(); rx.feed(y.data(), y.size());
        const DtrTelemetry f = run(y), t = tel(rx);
        CHECK(f.blocksOk == 3 && f.blocksBad == 0 && same(f, t), "reset after a cut level: %d bursts, %d rejected, a new receiver %d and %d", (int)t.blocksOk, (int)t.blocksBad, (int)f.blocksOk, (int)f.blocksBad);
    }
    for (int k = 0; k < 2; k++) {   // 2.5 s on one channel, then traffic of the same level right behind it
        const double dwell = k ? 0.2 : 0.06, guard = k ? 0.0007 : 0.0005; int n = 0;
        std::vector<cf32> x = quiet(5.0); level(x, 0.1, 2.5);
        for (double t = 2.6 + guard; t < 4.7; t += dwell + guard) { level(x, t, dwell); n++; }
        const DtrTelemetry t = run(x);
        CHECK(after(t, 2.59, kCh) >= n - 2 && after(t, 0) <= n && t.blocksBad <= 3, "behind a long level, %g ms: %d bursts of %d, rejected %d", dwell * 1e3, after(t, 2.59, kCh), n, (int)t.blocksBad);
    }
    {   // the same behind a level that a neighbour's spill cut shortly before it was rejected
        std::vector<cf32> x = quiet(2.4); level(x, 0.1, 2.02); level(x, 2.05, 0.0005, 10, kCh + 1);
        int n = 0; for (double t = 2.1207; t < 2.3; t += 0.0207) { level(x, t, 0.02); n++; }
        DtrReceiver rx; setup(rx); const size_t k = (size_t)(2.119 * kFs);
        rx.feed(x.data(), k); const int was = (int)tel(rx).blocksBad;
        rx.feed(x.data() + k, x.size() - k); const DtrTelemetry t = tel(rx);
        CHECK(after(t, 2.119, kCh) >= n - 1 && (int)t.blocksBad == was, "behind a cut level: %d bursts of %d, rejected %d", after(t, 2.119, kCh), n, (int)t.blocksBad - was);
    }
    {   // a steady carrier, 2.5 s of a stronger level on it, then bursts over the carrier; the carrier stops, then bursts of its own level
        std::vector<cf32> x = quiet(7.6); level(x, 0.1, 6.4); level(x, 2.6, 2.5, 5);
        int n = 0; for (double t = 5.1007; t < 6.4; t += 0.0607) { level(x, t, 0.06, 5); n++; }
        int k = 0; for (double t = 6.5007; t < 7.5; t += 0.0607) { level(x, t, 0.06); k++; }
        const DtrTelemetry t = run(x); const int a = after(t, 5.09, kCh), b = after(t, 6.4995, kCh);
        CHECK(a - b >= n - 2 && b >= k - 2 && a <= n + k, "levels on a carrier: %d bursts of %d, after it %d of %d", a - b, n, b, k);
    }
    {   // a carrier that is away for 5 ms every 3 s: rejected once each time, no burst
        std::vector<cf32> x = quiet(8.9); for (double t = 0.1; t < 9; t += 3) level(x, t, 2.995);
        const DtrTelemetry t = run(x);
        CHECK(t.blocksOk == 0 && t.blocksBad == 3, "a carrier that returns: %d bursts, rejected %d", (int)t.blocksOk, (int)t.blocksBad);
    }
    {   // weak bursts 4 s after 20 dB more gain: as many as without it
        std::vector<cf32> x = quiet(6.5); int n = 0; for (double t = 4.5; t < 6.4; t += 0.0205) level(x, t, 0.01, 0.1f, kCh - 9 + 7 * n++ % 19);
        const DtrTelemetry a = run(x);
        for (size_t i = (size_t)(0.5 * kFs); i < x.size(); i++) x[i] *= 10.f;
        const DtrTelemetry b = run(x);
        CHECK(after(a, 4.4) > n / 2 && after(b, 4.4) * 10 >= after(a, 4.4) * 9, "weak bursts after a gain step: %d of %d", after(b, 4.4), after(a, 4.4));
    }
    {   // a carrier that fades (Rayleigh, 50 Hz, 40 dB): its way out of a fade is no burst
        std::vector<cf32> x = quiet(8.0), c(x.size()); level(c, 0.1, 8, 5.6f); std::complex<double> h;
        for (size_t i = 0; i < x.size(); i++) {
            if (i % 64 == 0) { h = 0; for (int k = 0; k < 16; k++) h += std::polar(0.25, 2 * M_PI * (50 * std::cos(0.37 + k * 2.39996) * (double)i / kFs) + k * k * 1.7); }
            x[i] += c[i] * std::complex<float>(h);
        }
        const DtrTelemetry t = run(x);
        CHECK(t.blocksOk <= 4 && t.blocksBad >= 1, "a fading carrier: %d false bursts, rejected %d", (int)t.blocksOk, (int)t.blocksBad);
    }
    return testSummary("dtr_gap");
}
