// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PALplus (atv_palplus.h, ETS 300 731): the compander against the values of the standard, the vertical filter bank there and back, and the whole chain
// generator -> receiver: vertical detail an ordinary letterbox cannot show, fine luminance without false colour, the picture beside the anamorphic one.
#include "dect2/atv/atv_aspect.h"
#include "dect2/atv/atv_palplus.h"
#include "dect2/atv/atv_testkit.h"
#include "dect2/atv/atv_vbi.h"
#include "../common/jobs.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::atvkit;
static std::atomic<int> fails{0};
using testjobs::jprintf;
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL line %d: ", __LINE__); jprintf(__VA_ARGS__); jprintf("\n"); fails++; } } while (0)

static double lum(const AtvFrame& f, int x, int y) { const uint8_t* p = &f.rgba[((size_t)y * (size_t)f.width + (size_t)x) * 4]; return (0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2]) / 255; }

// The size of a vertical grating (cycles a picture height) in columns x0 .. x1
static double vertical(const AtvFrame& f, double cycles, int x0, int x1) {
    double best = 0; int n = 0;
    for (int x = x0; x < x1; x += 4, n++) {
        double c = 0, s = 0; int m = 0;
        for (int y = 40; y < f.height - 40; y++, m++) { const double a = 2 * M_PI * cycles * (y + 0.5) / f.height, v = lum(f, x, y) - 0.5; c += v * std::cos(a); s += v * std::sin(a); }
        best += 2 * std::hypot(c, s) / m;
    }
    return n ? best / n : 0;
}
// the mean colour (distance of the channels) in a rectangle
static double colourfulness(const AtvFrame& f, int x0, int x1, int y0, int y1) {
    double s = 0; int n = 0;
    for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++, n++) {
        const uint8_t* p = &f.rgba[((size_t)y * (size_t)f.width + (size_t)x) * 4];
        s += (std::max({p[0], p[1], p[2]}) - std::min({p[0], p[1], p[2]})) / 255.0;
    }
    return n ? s / n : 0;
}

constexpr double kFineV = 240, kFineMhz = 4.2;   // 240 cycles a picture: 480 lines, the letterbox has 430
static AtvGenConfig film(double cnr, int aspect) {
    AtvGenConfig c;
    c.cnrDb = cnr; c.aspect = aspect;
    c.pullAspect = [] { return 16.0 / 9; };
    c.pullVideo = [](double, int w, int h, float* y, float* u, float* v) {
        for (int r = 0; r < h; r++) for (int x = 0; x < w; x++) {
            const size_t i = (size_t)r * (size_t)w + (size_t)x;
            y[i] = 0.5f; u[i] = v[i] = 0;
            if (x < w / 3) y[i] += (float)(0.25 * std::cos(2 * M_PI * kFineV * (r + 0.5) / h));
            else if (x < 2 * w / 3) y[i] += (float)(0.25 * std::sin(2 * M_PI * kFineMhz * 52.0 * x / w));
            else { u[i] = r < h / 2 ? 0.15f : -0.1f; v[i] = r < h / 2 ? -0.1f : 0.2f; }
        }
        return true;
    };
    return c;
}

int main() {
    // ---- where the lines are
    int pic[2] = {0, 0}, hel[2] = {0, 0};
    for (int f = 0; f < 2; f++) for (int k = 0; k < kPlusRows; k++) { pic[f] += plusRowKind(f, k) == PlusRow::Picture; hel[f] += plusRowKind(f, k) == PlusRow::Helper; }
    CHECK(pic[0] == 215 && pic[1] == 215 && hel[0] == 72 && hel[1] == 72, "215 + 72 lines a field: %d %d, %d %d", pic[0], hel[0], pic[1], hel[1]);
    CHECK(plusRowKind(0, 0) == PlusRow::Blank && plusRowKind(1, 287) == PlusRow::Blank, "lines 23 and 623 carry the references");
    CHECK(plusHelperIndex(0, 1) == 0 && plusHelperIndex(0, 287) == 71 && plusHelperIndex(1, 0) == 0 && plusHelperIndex(1, 286) == 71 && plusRowKind(0, 37) == PlusRow::Picture && plusRowKind(1, 36) == PlusRow::Picture, "the first and the last of them");

    // ---- the compander: table 7 of the standard gives 143 for 128 + 5, 146 for 128 + 6 and 158 for 128 + 10
    CHECK(plusCompand(4, false) == 0 && std::lround(plusCompand(5, false)) == 15 && std::lround(plusCompand(6, false)) == 18 && std::lround(plusCompand(10, false)) == 30,
          "compander: %.2f %.2f %.2f %.2f", plusCompand(4, false), plusCompand(5, false), plusCompand(6, false), plusCompand(10, false));
    for (int fm = 0; fm < 2; fm++)
        for (double x : {-60.0, -20.0, 8.0, 30.0}) {
            const double y = plusCompand(x, fm), r = plusExpand(y, fm);
            if (std::fabs(y) < 108.9) CHECK(std::fabs(r - x) < 0.05, "expander: %.1f -> %.2f -> %.2f", x, y, r);
        }

    // ---- 576 lines -> letterbox and helper -> 576 lines
    for (int fm = 0; fm < 2; fm++) {
        const int w = 32;
        std::mt19937 g(5); std::uniform_real_distribution<float> d(0.f, 1.f);
        std::vector<float> s[2], b[2], h[2], o[2];
        for (int f = 0; f < 2; f++) { s[f].resize((size_t)kPlusRows * w); for (float& v : s[f]) v = d(g); b[f].assign(s[f].size(), 0.f); h[f] = b[f]; o[f] = b[f]; }
        const float* sp[2] = {s[0].data(), s[1].data()}; float* bp[2] = {b[0].data(), b[1].data()}; float* hp[2] = {h[0].data(), h[1].data()}; float* op[2] = {o[0].data(), o[1].data()};
        const float* bc[2] = {bp[0], bp[1]}; const float* hc[2] = {hp[0], hp[1]};
        const auto rms = [&] { double e = 0; int n = 0; for (int f = 0; f < 2; f++) for (int k = 8; k < 280; k++) for (int x = 0; x < w; x++, n++) { const double q = o[f][(size_t)k * w + x] - s[f][(size_t)k * w + x]; e += q * q; } return std::sqrt(e / n); };
        plusSplitLuma(sp, w, fm, bp, hp);
        plusJoinLuma(bc, hc, w, fm, op);
        const double with = rms();
        for (auto& v : h) std::fill(v.begin(), v.end(), 0.f);
        plusJoinLuma(bc, hc, w, fm, op);
        const double without = rms();
        CHECK(with < 0.02 && without > 0.08, "%s: error %.4f with the helper, %.4f without", fm ? "film" : "camera", with, without);
        printf("  filter bank, %s: %.4f with the helper, %.4f without\n", fm ? "film" : "camera", with, without);
    }

    // the receiver runs of everything below, side by side: film mode without and with PALplus, the moving card as PALplus and anamorphic, a noisy signal
    const int W = 768;
    Run runs[5];
    testjobs::Jobs jobs;
    for (int k : {0, 1, 2, 3, 4}) jobs.add([k, &runs] {
        if (k < 2) {
            AtvGenConfig c = film(60, kAtvAspectPlus); c.cfoHz = 20e3; c.sroPpm = 10;   // little noise: it would count as false colour
            Options o; o.onTime = [k](AtvReceiver& rx, double) { rx.setPalPlus(k != 0); };
            runs[k] = run(c, 2.2, o);
        } else if (k < 4) {
            AtvGenConfig c; c.cnrDb = 42; c.aspect = k == 2 ? kAtvAspectPlus : kAtvAspect169;
            runs[k] = run(c, 2.2);
        } else runs[k] = run(film(24, kAtvAspectPlus), 2.2);
    });
    jobs.run();

    // ---- the whole chain, film mode
    double fine[2], wrong[2];
    for (int on = 0; on < 2; on++) {
        const Run& r = runs[on];
        CHECK(r.frame && r.tel.colour, "a colour picture");
        if (!r.frame) return 1;
        CHECK(r.tel.wssText == (on ? kAtvPlusText : atvWssAspectName(kAtvWssBox169)) && r.frame->wide == (on != 0), "format '%s', wide %d", r.tel.wssText.c_str(), (int)r.frame->wide);
        CHECK(r.tel.flags.find("film") != std::string::npos && r.tel.flags.find("PALplus helper") != std::string::npos, "flags '%s'", r.tel.flags.c_str());
        fine[on] = vertical(*r.frame, kFineV, 30, W / 3 - 30);
        wrong[on] = colourfulness(*r.frame, W / 3 + 40, 2 * W / 3 - 40, 120, 456);
        if (on) {
            CHECK(std::fabs(lum(*r.frame, 5 * W / 6, 20) - 0.5) < 0.06 && std::fabs(lum(*r.frame, 5 * W / 6, 556) - 0.5) < 0.06, "the picture fills the screen: %.3f %.3f", lum(*r.frame, 5 * W / 6, 20), lum(*r.frame, 5 * W / 6, 556));
            double q[3], p[3];
            meanRgb(*r.frame, 5 * W / 6 - 40, 80, 5 * W / 6 + 40, 240, q); meanRgb(*r.frame, 5 * W / 6 - 40, 340, 5 * W / 6 + 40, 500, p);
            const auto isColour = [&](const double* a, double U, double V) { return std::fabs(a[0] - (0.5 + 1.1403 * V)) < 0.05 && std::fabs(a[1] - (0.5 - 0.3939 * U - 0.5808 * V)) < 0.05 && std::fabs(a[2] - (0.5 + 2.0284 * U)) < 0.06; };
            CHECK(isColour(q, 0.15, -0.1) && isColour(p, -0.1, 0.2), "colours %.2f %.2f %.2f and %.2f %.2f %.2f", q[0], q[1], q[2], p[0], p[1], p[2]);
            // the fine luminance itself is there
            double c4 = 0, s4 = 0; int n = 0;
            for (int y = 200; y < 380; y++) for (int x = W / 3 + 40; x < 2 * W / 3 - 40; x++, n++) { const double a = 2 * M_PI * kFineMhz * 52.0 * x / W, v = lum(*r.frame, x, y) - 0.5; c4 += v * std::cos(a); s4 += v * std::sin(a); }
            const double amp = 2 * std::hypot(c4, s4) / n;
            CHECK(amp > 0.12, "luminance at %.1f MHz: %.3f of 0.25", kFineMhz, amp);
            printf("  luminance at %.1f MHz: %.3f of 0.25\n", kFineMhz, amp);
        }
    }
    CHECK(fine[1] > 0.15 && fine[1] > 4 * fine[0], "480 lines of vertical detail: %.3f with PALplus, %.3f in the letterbox (0.25 sent)", fine[1], fine[0]);
    CHECK(wrong[1] < 0.05 && wrong[0] > 2 * wrong[1], "false colour of fine luminance: %.3f with PALplus, %.3f without", wrong[1], wrong[0]);
    printf("  vertical detail %.3f (letterbox %.3f), false colour %.3f (ordinary decoder %.3f)\n", fine[1], fine[0], wrong[1], wrong[0]);

    // ---- camera mode: the moving test card, against the same card in the anamorphic frame
    {
        const AtvGenConfig c;
        const Run &p = runs[2], &a = runs[3];
        CHECK(p.frame && a.frame && p.tel.wssText == kAtvPlusText && p.tel.flags.find("film") == std::string::npos, "camera: '%s', '%s'", p.tel.wssText.c_str(), p.tel.flags.c_str());
        if (p.frame && a.frame) {
            AtvFormat f; atvMakeFormat(c.sys, c.colour, f);
            const AtvCard card(f);
            // the card as it was sent: 4:3 in the middle of the 16:9 frame. Its moving parts are somewhere else in both, so they count the same
            const int H = 2 * f.fieldRows;
            std::vector<float> want((size_t)H * W);
            for (int fld = 0; fld < 2; fld++) {
                std::vector<float> y[2], u[2], v[2];
                for (int k = 0; k < 2; k++) { y[k].resize((size_t)f.fieldRows * W); u[k] = v[k] = y[k]; }
                card.renderField(fld, 2.0 + fld / f.fieldHz, 50, y[0].data(), u[0].data(), v[0].data());
                atvFitPlanes(y[0].data(), u[0].data(), v[0].data(), W, f.fieldRows, atvFitSource(kAtvAspectValue43, kAtvAspectValue169), y[1].data(), u[1].data(), v[1].data());
                for (int k = 0; k < f.fieldRows; k++) std::copy_n(y[1].data() + (size_t)k * W, W, want.data() + (size_t)(2 * k + fld) * W);
            }
            const auto off = [&](const AtvFrame& g, int x0, int x1, int y0, int y1) {
                double e = 0; int n = 0;
                for (int y = y0; y < y1; y++) { if (card.inMultiburst(y)) continue; for (int x = x0; x < x1; x++, n++) e += std::fabs(lum(g, x, y) - want[(size_t)y * W + x]); }
                return n ? e / n : 0.0;
            };
            const double ep = off(*p.frame, 8, W - 8, 8, 568), ea = off(*a.frame, 8, W - 8, 8, 568);
            printf("  off the card sent: PALplus %.4f, anamorphic %.4f\n", ep, ea);
            CHECK(ep < 1.15 * ea, "PALplus is %.4f off the card, the anamorphic frame %.4f", ep, ea);
        }
    }
    // ---- a noisy signal: the helper steps back, the picture stays
    {
        const Run& r = runs[4];
        CHECK(r.frame && r.tel.colour, "C/N 24 dB");
        if (r.frame) { const double m = lum(*r.frame, 5 * W / 6, 288); (void)m; double q[3]; meanRgb(*r.frame, 5 * W / 6 - 40, 80, 5 * W / 6 + 40, 240, q); CHECK(std::fabs(q[2] - 0.8) < 0.1 && std::fabs(q[0] - 0.39) < 0.1, "colours in noise %.2f %.2f %.2f", q[0], q[1], q[2]); }
    }
    if (fails) printf("atv palplus: %d FAILED\n", fails.load()); else printf("atv palplus: all passed\n");
    return fails ? 1 : 0;
}
