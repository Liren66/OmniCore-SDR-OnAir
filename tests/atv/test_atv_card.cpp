// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The analog TV test card's tests (atv_card.h), read back from the card itself: the frame strip lights the cell of the frame (25 cells at
// 625/50, 30 at 525/60), the sync flash is white just after a whole second and black otherwise, the field number differs between the
// fields, the hand moves while the bars stay still, the black level bars sit below and above black, the 2T pulse and the bar reach white,
// the colour patches, the corner arrows; and the card as a narrow band TV picture.
#include "dect2/atv/atv_card.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_std.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static double lum(const std::vector<uint8_t>& p, int w, int x, int y) {
    const uint8_t* q = &p[((size_t)y * w + x) * 4];
    return (0.299 * q[0] + 0.587 * q[1] + 0.114 * q[2]) / 255.0;
}

int main() {
    const struct { int sys; const char* name; int cells; double fps; } systems[] = {{kAtvB, "625/50", 25, 25.0}, {kAtvM, "525/60", 30, 30000.0 / 1001}};
    for (const auto& S : systems) {
        AtvFormat f;
        CHECK(atvMakeFormat(S.sys, 0, f), "%s: format", S.name);
        AtvCard card(f);
        const int W = card.width(), H = card.height();
        std::vector<uint8_t> rgba;
        // the frame strip
        int sx0, sx1, sy0, sy1, cells;
        card.stripArea(sx0, sx1, sy0, sy1, cells);
        CHECK(cells == S.cells, "%s: %d cells in the frame strip (want %d)", S.name, cells, S.cells);
        for (int k : {0, 1, 7, S.cells - 1, S.cells, S.cells + 3}) {
            card.referenceFrame(k / S.fps + 0.3, (uint64_t)k, rgba);   // + 0.3 s: clear of the flash
            int lit = -1, bright = 0;
            for (int i = 0; i < cells; i++) {
                const int cx = sx0 + (sx1 - sx0) * (2 * i + 1) / (2 * cells);
                if (lum(rgba, W, cx, (sy0 + sy1) / 2) > 0.8) { lit = i; bright++; }
            }
            CHECK(bright == 1 && lit == k % cells, "%s: frame %d lights cell %d (%d lit, want %d)", S.name, k, lit, bright, k % cells);
        }
        // the sync flash
        int fx0, fx1, fy0, fy1;
        card.flashArea(fx0, fx1, fy0, fy1);
        const int fcx = (fx0 + fx1) / 2, fcy = (fy0 + fy1) / 2;
        card.referenceFrame(3.005, 75, rgba);
        const double on = lum(rgba, W, fcx, fcy), on2 = lum(rgba, W, fcx, fcy + 1);
        card.referenceFrame(3.5, 87, rgba);
        const double off = lum(rgba, W, fcx, fcy);
        printf("%s: flash %.2f %.2f just after the second, %.2f in the middle of it\n", S.name, on, on2, off);
        CHECK(on > 0.85 && on2 > 0.85 && off < 0.15, "%s: the flash is white after a whole second (%.2f %.2f) and black between (%.2f)", S.name, on, on2, off);
        // the field number: the two fields differ there, and only a little elsewhere in that column
        {
            const int rows = f.fieldRows;
            std::vector<float> y0((size_t)rows * W), u0(y0.size()), v0(y0.size()), y1(y0.size()), u1(y0.size()), v1(y0.size());
            card.renderField(0, 1.5, 37, y0.data(), u0.data(), v0.data());
            card.renderField(1, 1.5, 37, y1.data(), u1.data(), v1.data());
            int diff = 0;
            for (int r = fy1 / 2 + 2; r < std::min(rows, (int)std::lround(0.92 * H) / 2 - 1); r++)
                for (int x = fx0; x < fx1; x++) if (std::fabs(y0[(size_t)r * W + x] - y1[(size_t)r * W + x]) > 0.5f) diff++;
            CHECK(diff > 40, "%s: the field number differs between the fields (%d pixels)", S.name, diff);
            // black level: 4 % below black, 4 % and 10 % above it, on black (field 0, the rows of the bars)
            const int px0 = (int)std::lround(0.06 * W), px1 = (int)std::lround(0.30 * W), bw = (px1 - px0) / 7, pr = (int)std::lround(0.535 * H) / 2;
            const float below = y0[(size_t)pr * W + px0 + bw * 3 / 2], gap = y0[(size_t)pr * W + px0 + bw / 2], above = y0[(size_t)pr * W + px0 + bw * 7 / 2],
                        ten = y0[(size_t)pr * W + px0 + bw * 11 / 2];
            printf("%s: black level bars %.3f %.3f %.3f on %.3f\n", S.name, below, above, ten, gap);
            CHECK(below < -0.03f && std::fabs(gap) < 0.01f && std::fabs(above - 0.04f) < 0.01f && std::fabs(ten - 0.10f) < 0.01f,
                  "%s: black level bars %.3f %.3f %.3f on %.3f", S.name, below, above, ten, gap);
            // the 2T pulse and the bar reach white; black between them
            const int qx0 = (int)std::lround(0.70 * W), qx1 = (int)std::lround(0.94 * W);
            float pk = 0;
            for (int x = qx0 + (qx1 - qx0) / 5 - 4; x <= qx0 + (qx1 - qx0) / 5 + 4; x++) pk = std::max(pk, y0[(size_t)pr * W + x]);
            const float bar = y0[(size_t)pr * W + qx0 + (int)(0.66 * (qx1 - qx0))], mid = y0[(size_t)pr * W + qx0 + (int)(0.31 * (qx1 - qx0))];
            printf("%s: 2T pulse peak %.3f, bar %.3f, between %.3f\n", S.name, pk, bar, mid);
            CHECK(pk > 0.6f && std::fabs(bar - 1.f) < 0.05f && std::fabs(mid) < 0.05f, "%s: 2T pulse %.3f, bar %.3f, between %.3f", S.name, pk, bar, mid);
        }
        // the hand moves, the bars stay
        {
            std::vector<uint8_t> a, b;
            card.referenceFrame(0.3, 7, a);
            card.referenceFrame(1.3, 7, b);   // the same frame number: only time-driven parts change
            int bx0, bx1, by0, by1;
            card.barsArea(bx0, bx1, by0, by1);
            int barDiff = 0, circDiff = 0;
            for (int y = by0; y < by1; y++) for (int x = bx0; x < bx1; x++) if (std::abs((int)a[((size_t)y * W + x) * 4] - (int)b[((size_t)y * W + x) * 4]) > 2) barDiff++;
            const int cx = W / 2, cy = (int)(0.76 * H), R = (int)(0.16 * H);
            for (int y = cy - R; y < cy + R; y++) for (int x = cx - R; x < cx + R; x++) if (std::abs((int)a[((size_t)y * W + x) * 4] - (int)b[((size_t)y * W + x) * 4]) > 40) circDiff++;
            CHECK(barDiff == 0 && circDiff > 100, "%s: the hand moved (%d pixels) and the bars did not (%d)", S.name, circDiff, barDiff);
            // colour patches: skin tone, red, blue (RGB at their centres)
            const int gx = (int)std::lround(0.33 * W);
            auto px = [&](double fy) { return &a[((size_t)std::lround(fy * H) * W + gx) * 4]; };
            const uint8_t *skin = px(0.65), *red = px(0.76), *blue = px(0.87);
            printf("%s: skin %d %d %d, red %d %d %d, blue %d %d %d\n", S.name, skin[0], skin[1], skin[2], red[0], red[1], red[2], blue[0], blue[1], blue[2]);
            CHECK(skin[0] > skin[1] && skin[1] > skin[2] && skin[0] > 180, "%s: skin tone %d %d %d", S.name, skin[0], skin[1], skin[2]);
            CHECK(red[0] > 150 && red[1] < 50 && red[2] < 50 && blue[2] > 150 && blue[0] < 50 && blue[1] < 50, "%s: red %d %d %d, blue %d %d %d", S.name, red[0], red[1], red[2], blue[0], blue[1], blue[2]);
            // the corner arrows: white at the tip, black at the far side of the corner box
            const int aw = (int)std::lround(0.05 * W), ah = (int)std::lround(0.065 * H);
            const double tip = lum(a, W, W - 9, H - 9), back = lum(a, W, W - aw + 3, H - ah + 3);
            CHECK(tip > 0.7 && back < 0.2, "%s: corner arrow %.2f at the tip, %.2f behind", S.name, tip, back);
        }
    }
    // the card as a narrow band TV picture: 120 lines across, two pictures differ (the strip and the clock move) and span black to white
    {
        NbtvFormat F = nbtvMechanical(120, 12.5);
        F.vertical = false;
        const double rate = 2e6;
        AtvNbtvGen g(F, rate, kNbtvPictureCard), plain(F, rate, 0);
        const size_t n = (size_t)(rate / F.frameHz);
        std::vector<float> p1(n), p2(n), q(n);
        g.generate(p1.data(), n);
        g.generate(p2.data(), n);
        plain.generate(q.data(), n);
        double lo = 1, hi = 0, d12 = 0, dq = 0;
        for (size_t i = 0; i < n; i++) { if (p1[i] > 0.05f) { lo = std::min(lo, (double)p1[i]); hi = std::max(hi, (double)p1[i]); } d12 += std::fabs(p1[i] - p2[i]); dq += std::fabs(p1[i] - q[i]); }
        d12 /= (double)n; dq /= (double)n;
        printf("narrow band TV card: levels %.3f .. %.3f, picture to picture %.4f, against the bars %.4f\n", lo, hi, d12, dq);
        CHECK(lo < 0.36 && hi > 0.95, "narrow band TV card spans black to white (%.3f .. %.3f)", lo, hi);
        CHECK(d12 > 1e-4 && dq > 0.02, "narrow band TV card moves (%.4f) and is not the bars (%.4f)", d12, dq);
    }
    if (fails) { printf("%d FAILED\n", fails); return 1; }
    printf("ALL PASSED\n");
    return 0;
}
