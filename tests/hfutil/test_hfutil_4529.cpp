// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// STANAG 4529: bit errors against noise, fading, carrier and clock error, gaps, impulses, the choice of the rate, what the bits carry, and
// no name for noise or other signals. SNR in 3 kHz. Simulated signals only. HFU4529_SWEEP=1 prints the error rate tables instead.
#include "dect2/hfutil/hfu_4529.h"
#include "../common/cpu_time.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::hfu;

namespace {
struct Chan { double snr = 99, cfo = 0, ppm = 0, delayMs = 0, spreadHz = 0; bool gap = false, impulses = false; };

// a path that fades with a Gaussian Doppler spectrum (two-sided 2-sigma width = spreadHz)
struct Fade {
    std::vector<double> f, p;
    double spread;
    Fade(double s, std::mt19937& g) : spread(s) { std::normal_distribution<double> n(0, s / 2); std::uniform_real_distribution<double> u(0, 6.2831853); for (int i = 0; i < 24; i++) { f.push_back(n(g)); p.push_back(u(g)); } }
    cf32 at(double t) const { if (spread <= 0) return cf32(1, 0); double r = 0, q = 0; for (size_t i = 0; i < f.size(); i++) { const double a = 6.2831853 * f[i] * t + p[i]; r += std::cos(a); q += std::sin(a); } return cf32((float)(r / std::sqrt(24.0)), (float)(q / std::sqrt(24.0))); }
};
std::vector<cf32> channel(const std::vector<cf32>& in, const Chan& c, uint32_t seed) {
    std::mt19937 g(seed * 7919u + 3);
    Fade a(c.spreadHz, g), b(c.spreadHz, g);
    double pw = 0; size_t np = 0;
    for (auto& s : in) if (std::norm(s) > 0) { pw += std::norm(s); np++; }
    pw /= (double)std::max<size_t>(np, 1);
    const size_t d = (size_t)(c.delayMs * 24);
    std::vector<cf32> o(in.size());
    const double r = 1 + c.ppm * 1e-6, ph0 = (double)(g() % 628) / 100;
    std::normal_distribution<float> n(0, c.snr > 90 ? 0.f : (float)std::sqrt(pw / std::pow(10, c.snr / 10) * 8 / 2));
    cf32 ga, gb;
    for (size_t i = 0; i < o.size(); i++) {
        if (i % 48 == 0) { ga = a.at((double)i / 24000); gb = b.at((double)i / 24000); }
        const double t = (double)i * r; const size_t k = (size_t)t; const float fr = (float)(t - (double)k);
        const auto get = [&](size_t j) { return j < in.size() ? in[j] : cf32(0, 0); };
        cf32 v = (get(k) * (1 - fr) + get(k + 1) * fr) * ga;
        if (d) v = (v + (k >= d ? get(k - d) * (1 - fr) + get(k - d + 1) * fr : cf32(0, 0)) * gb) * 0.70710678f;
        const double w = std::fmod(6.283185307179586 * c.cfo * (double)i / 24000 + ph0, 6.283185307179586);
        v *= cf32((float)std::cos(w), (float)std::sin(w));
        if (c.snr < 90) v += cf32(n(g), n(g));
        if (c.impulses && i % 12000 < 12) v += cf32((float)std::sqrt(pw) * 30, 0);
        if (c.gap && i % 240000 >= 120000 && i % 240000 < 124800) v = cf32(0, 0);
        o[i] = v;
    }
    return o;
}
std::vector<uint8_t> prbs(size_t n, uint32_t s) { std::mt19937 g(s); std::vector<uint8_t> b(n); for (auto& x : b) x = (uint8_t)(g() & 1); return b; }

struct Out { std::vector<uint8_t> bits; std::string text; S4529Status st; int pdus = 0; double cpu = 0; };
Out run(const std::vector<cf32>& s, int force = -1, double carrier = 1800) {
    Out o;
    Stanag4529Rx rx(carrier);
    rx.forceProfile(force);
    rx.setBitSink([&](uint8_t b) { o.bits.push_back(b); });
    rx.setTextSink([&](const std::string& t) { o.text += t; });
    rx.setD5066Sink([&](const D5066& d) { o.pdus += d.dataCrcOk; });
    const double t0 = processCpuSecs();
    for (size_t i = 0; i < s.size(); i += 2048) { rx.push(s.data() + i, std::min<size_t>(2048, s.size() - i)); if (rx.status().state) o.st = rx.status(); }
    o.cpu = (processCpuSecs() - t0) / ((double)s.size() / 24000);
    return o;
}
// error rate of the bits after the best alignment; 0.5 when the message did not come
double ber(const std::vector<uint8_t>& rx, const std::vector<uint8_t>& ref) {
    size_t best = ref.size() / 2;
    const size_t probe = std::min<size_t>(ref.size(), 200);
    for (size_t o = 0; o < rx.size() && o < 60000; o++) {
        size_t e = 0;
        for (size_t i = 0; i < probe && e < 80; i++) e += o + i >= rx.size() || rx[o + i] != ref[i];
        if (e >= 80) continue;
        e = 0;
        for (size_t i = 0; i < ref.size(); i++) e += o + i >= rx.size() || rx[o + i] != ref[i];
        best = std::min(best, e);
    }
    return (double)best / (double)ref.size();
}
struct Res { double ber = 0; int clean = 0; };
Res trials(const S4529GenCfg& g, Chan c, int n, double sec, int force = -1) {
    Res r;
    for (int i = 0; i < n; i++) {
        const auto b = prbs((size_t)(g.bps * sec), 100u + (uint32_t)i);
        Chan k = c; if (i & 1) { k.cfo = -k.cfo; k.ppm = -k.ppm; }
        const double e = ber(run(channel(genStanag4529(g, b), k, (uint32_t)i + 1), force, g.carrierHz).bits, b);
        r.ber += e / n; r.clean += e == 0;
    }
    return r;
}
int prof(int bps, bool lng) { const int p = bps == 1200 ? 0 : bps == 600 ? 1 : bps == 300 ? 2 : bps == 150 ? 3 : 4; return p + (lng ? 10 : 0); }
}  // namespace

int main() {
    if (const char* sw = std::getenv("HFU4529_SWEEP")) {      // "bps long fade(0/1) from to step n"
        int bps, lng, fade, n; double a, z, s;
        if (std::sscanf(sw, "%d %d %d %lf %lf %lf %d", &bps, &lng, &fade, &a, &z, &s, &n) != 7) return 2;
        S4529GenCfg g; g.bps = bps; g.longIntl = lng;
        for (double q = a; q <= z + 1e-9; q += s) {
            Chan c; c.snr = q; c.cfo = 20;
            if (fade == 1) { c.delayMs = bps == 75 ? 5 : 2; c.spreadHz = bps == 75 ? 5 : 1; }
            if (fade == 2) { c.delayMs = 1; c.spreadHz = 1; }
            const Res r = trials(g, c, n, bps == 75 ? 20 : 10, prof(bps, lng));
            std::printf("%d %s %s %5.1f dB: BER %.1e, %d of %d clean\n", bps, lng ? "long" : "short", fade ? "fading" : "noise", q, r.ber, r.clean, n);
        }
        return 0;
    }
    S4529GenCfg g;
    // every rate and interleaver, the rate found by the receiver, noise free
    for (int bps : {1200, 600, 300, 150, 75}) for (bool l : {false, true}) {
        g.bps = bps; g.longIntl = l;
        const auto b = prbs((size_t)(bps * 6), 5);
        const Out o = run(channel(genStanag4529(g, b), {30, 40, 20}, 1));
        CHECK(ber(o.bits, b) == 0 && o.st.mode.rfind(std::to_string(bps) + " bit/s coded", 0) == 0 && (o.st.mode.find("long") != std::string::npos) == l, "%d %d: ber %.3f, %s, %llu frames, fit %.3f", bps, l, ber(o.bits, b), o.st.mode.c_str(), (unsigned long long)o.st.frames, o.st.codeFit);
    }
    for (int bps : {600, 1200, 1800}) {
        g = {}; g.bps = bps; g.coded = false; g.tailSec = 0.5;
        const auto b = prbs((size_t)(bps * 6), 5);
        const Out o = run(channel(genStanag4529(g, b), {30, 40, 20}, 1), bps == 1800 ? 6 : bps == 1200 ? 7 : 8);
        CHECK(ber(o.bits, b) == 0, "uncoded %d: ber %.4f", bps, ber(o.bits, b));
    }
    const auto many = [&](const char* n, int bps, Chan c, int need) {
        S4529GenCfg q; q.bps = bps;
        const Res r = trials(q, c, 40, 6);
        std::printf("%-28s %d bit/s: %d of 40 clean, BER %.1e\n", n, bps, r.clean, r.ber);
        CHECK(r.clean >= need, "%s", n);
    };
    { Chan c; c.snr = 4; c.cfo = 75; c.ppm = 50; many("offset 75 Hz, clock 50 ppm", 300, c, 38); }
    { Chan c; c.snr = 15; c.cfo = 20; c.delayMs = 1; c.spreadHz = 1; many("two paths 1 ms, 1 Hz", 300, c, 36); }
    { Chan c; c.snr = 12; c.impulses = true; many("impulses", 300, c, 38); }
    { Chan c; c.snr = 12; c.gap = true; many("0.2 s of zeros", 75, c, 36); }
    // what the bits carry
    {
        std::string t; for (int i = 0; i < 6; i++) t += "THE QUICK BROWN FOX 1234567890 ";
        g = {};
        Out o = run(channel(genStanag4529(g, ita2Bits(t, 1)), {15, 10}, 1));
        CHECK(o.text.find(t.substr(0, 150)) != std::string::npos && o.st.content == "ITA2 start-stop text", "ITA2: %s '%s'", o.st.content.c_str(), o.text.substr(0, 60).c_str());
        std::vector<uint8_t> a; for (char ch : t) for (int k = 0; k < 8; k++) a.push_back((uint8_t)((ch >> k) & 1));
        o = run(channel(genStanag4529(g, a), {15, 10}, 1));
        CHECK(o.text.find(t.substr(0, 150)) != std::string::npos && o.st.content == "plain ASCII text", "ASCII: %s '%s'", o.st.content.c_str(), o.text.substr(0, 60).c_str());
        a.clear();
        for (int f = 0; f < 3; f++) for (uint8_t v : make5066NonArq({1, 2, 3, 4, 5, 6, 7, 8}, 0x123, 0x456)) for (int k = 0; k < 8; k++) a.push_back((uint8_t)((v >> k) & 1));
        o = run(channel(genStanag4529(g, a), {15, 10}, 1));
        CHECK(o.pdus == 3 && o.st.content == "STANAG 5066 frames", "5066: %d %s", o.pdus, o.st.content.c_str());
        g.bps = 1200;
        o = run(channel(genStanag4529(g, prbs(9000, 3)), {25, 10}, 1));
        CHECK(o.text.empty() && o.st.content == "encrypted or unknown, only counted", "random: %s", o.st.content.c_str());
    }
    // other signals and noise: never named
    const char* full = std::getenv("ONAIR_TEST_LONG");
    const double sec = full ? 600 : 60;
    const auto quiet = [&](const char* n, const std::vector<cf32>& s) { const Out o = run(s); std::printf("%-28s %.0f s, cpu %.2f %% of a core\n", n, (double)s.size() / 24000, o.cpu * 100); CHECK(o.st.state == 0 && o.bits.empty(), "%s named: %s", n, o.st.why.c_str()); };
    const size_t len = (size_t)(sec * 24000);
    std::mt19937 rg(9);
    std::normal_distribution<float> nd(0, 1);
    std::vector<cf32> z(len);
    for (auto& v : z) v = cf32(nd(rg), nd(rg));
    quiet("noise", z);
    for (size_t i = 0; i < len; i++) z[i] = cf32((float)std::cos(i * 0.4712389), (float)std::sin(i * 0.4712389)) + cf32(nd(rg), nd(rg)) * 0.05f;
    quiet("carrier", z);
    for (size_t i = 0; i < len; i++) { const double t = (double)i / 24000, f = 120 + 25 * std::sin(3 * t); cf32 v; for (int h = 3; h < 24; h++) { const double a = 6.2831853 * (120 * t * h + 25.0 / 3 * h * (1 - std::cos(3 * t)) / 6.2831853 * 6.2831853) + h; v += cf32((float)std::cos(a), (float)std::sin(a)) * (float)(1 + std::sin(t * 11 + h)); } (void)f; z[i] = v * (float)std::max(0.0, std::sin(t * 7)) + cf32(nd(rg), nd(rg)) * 0.1f; }
    quiet("voice-like", z);
    for (SerialStd sd : {SerialStd::Stanag4285, SerialStd::Mil110}) {
        SerialGenCfg c; c.std = sd; c.bps = 600;
        quiet(sd == SerialStd::Mil110 ? "MIL-STD-188-110" : "STANAG 4285", channel(genSerial(c, prbs((size_t)(600 * sec), 4)), {20, 15}, 2));
    }
    { g = {}; g.longIntl = true; const auto s = channel(genStanag4529(g, prbs(6000, 1)), {10, 10}, 1); const Out o = run(s); std::printf("with a signal: cpu %.2f %% of a core\n", o.cpu * 100); }
    return testSummary("hfutil_4529");
}
