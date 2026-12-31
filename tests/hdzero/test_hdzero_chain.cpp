// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero from a picture to pixels: test encoder, generator, a faulty path, receiver, picture decoder.
#include "dect2/hdzero/hdzero_gen.h"
#include "dect2/hdzero/hdzero_picture.h"
#include "dect2/hdzero/hdzero_picture_gen.h"
#include "dect2/hdzero/hdzero_rx.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstring>
using namespace dect2;
using namespace dect2::hdzero;

static double psnr(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    double e = 0;
    for (size_t i = 0; i < a.size(); i++) { const double d = (double)a[i] - b[i]; e += d * d; }
    return e > 0 ? 10 * std::log10(255.0 * 255.0 * (double)a.size() / e) : 99;
}

int main() {
    const Mode& m = *modeOf(ModeId::P720x60);
    const PictureShape shape{m.unitsX, m.unitsY, m.cellsPerUnit};
    const PicturePlanes src = testPicture(shape.width(), shape.height(), 7);
    const std::vector<uint8_t> cells = encodePicture(shape, src);

    // snrDb 200: clean. gapMs: samples of zeros in the fourth frame. trust: -1 the receiver's own, 255 every received cell taken as sure
    const auto run = [&](double snr, double gapMs, int trust, double* worst) {
        GenConfig g;
        g.rateHz = 30e6; g.snrDb = snr; g.offsetHz = 40e3; g.clockPpm = 10; g.echoDb = -6; g.echoTurns = 0.3;
        Generator gen(g, [&](uint64_t, std::vector<uint8_t>& c) { c = cells; });
        std::vector<cf32> x;
        for (int i = 0; i < 8; i++) gen.next(x);
        if (gapMs > 0) std::fill_n(x.begin() + (ptrdiff_t)(0.0531 * g.rateHz), (size_t)(gapMs * 1e-3 * g.rateHz), cf32(0, 0));
        Receiver rx(g.rateHz);
        PictureDecoder dec;
        dec.configure(shape);
        std::vector<uint8_t> flat, sureAll;
        double sum = 0;
        int n = 0, broken = 0;
        *worst = 99;
        rx.onPicture = [&](const Picture& p) {
            flat.assign((size_t)p.sent, 255);
            sureAll.assign((size_t)p.sent, 255);
            for (const auto& l : p.lost) std::fill(flat.begin() + l.first, flat.begin() + l.second, (uint8_t)0);
            for (int i = 0; i < p.sent; i++) broken += (p.reliability[i] == 0) != (flat[(size_t)i] == 0);
            dec.feed(0, (size_t)p.sent, p.cells, trust < 0 ? p.reliability : sureAll.data());
            const double q = psnr(src.y, dec.finish().y);
            sum += q; n++;
            *worst = std::min(*worst, q);
        };
        rx.push(x.data(), x.size());
        CHECK(n >= 5 && broken == 0, "%.0f dB, gap %.0f ms: %d pictures, %d cells with reliability against the lost list", snr, gapMs, n, broken);
        return n ? sum / n : 0.0;
    };
    struct Case { const char* name; double snr, gapMs, mean, worst; };
    for (const Case& c : {Case{"clean", 200, 0, 30.5, 30.5}, {"20 dB", 20, 0, 30.2, 30.0}, {"16 dB", 16, 0, 27.8, 27.5}, {"1 ms gap", 30, 1, 30.5, 30.5}}) {
        double worst, flatWorst;
        const double own = run(c.snr, c.gapMs, -1, &worst), sure = run(c.snr, c.gapMs, 255, &flatWorst);
        printf("%-8s PSNR %.2f dB (worst %.2f), with every cell taken as sure %.2f dB (worst %.2f)\n", c.name, own, worst, sure, flatWorst);
        CHECK(own >= c.mean && worst >= c.worst, "%s: %.2f dB, worst %.2f", c.name, own, worst);
        // where the path is bad, trusting every cell must be worse
        if (c.snr == 16 || c.gapMs > 0) CHECK(own > sure + 0.01, "%s: reliability does not help, %.2f against %.2f dB", c.name, own, sure);
    }
    return testSummary("hdzero chain");
}
