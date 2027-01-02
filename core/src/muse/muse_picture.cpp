// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Picture reconstruction. A field sends every other point of a 748 wide grid (a quincunx).
//  - Moving areas: the missing points come from this field alone, through a diamond-passband half-band filter. Our design:
//    the ideal response sinc((x+y)/2) sinc((x-y)/2) out to |x|+|y| = 5, with a raised cosine window, unit gain.
//  - Still areas (our design, from first principles): when the same field one frame ago was sampled at the other points,
//    its samples are the missing ones. Motion is judged by comparing samples taken at equal points two frames apart
//    (now with two frames ago, one frame ago with three frames ago). The motion vector of the control signal is not used.

#include "dect2/muse/muse_picture.h"
#include "muse_simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kStillBelow = 7.0f, kMovingAbove = 15.0f;   // mean sample difference, in levels
constexpr int kReach = 5;                                   // of the diamond filter, in grid points

// Rows of samples lie dense, 8 samples of margin in front and at least 10 behind: every loop runs in whole vectors of 8.
constexpr int kEdge = 8, kLumaV = (kLumaN + 7) / 8 * 8, kStride = kEdge + kLumaV + 16;
constexpr int kChromaV = (kChromaN + 7) / 8 * 8, kChromaStride = kEdge + kChromaV + 8;
constexpr int kWideV = (kPicW + 7) / 8 * 8 + 16;

// Weights of the diamond filter by |y| and by the place of |x| among the points of that row (odd |x| in even rows, even |x| in odd ones)
struct Diamond {
    float w[kReach + 1][3] = {};
    Diamond() {
        auto sinc = [](double x) { return std::fabs(x) < 1e-9 ? 1.0 : std::sin(kPi * x) / (kPi * x); };
        double sum = 0;
        for (int y = 0; y <= kReach; y++)
            for (int x = 1 - (y & 1); x + y <= kReach; x += 2) {
                const double v = sinc((x + y) / 2.0) * sinc((x - y) / 2.0) * (0.5 + 0.5 * std::cos(kPi * (x + y) / (kReach + 2.0)));
                w[y][x / 2] = (float)v;
                sum += v * (x ? 2 : 1) * (y ? 2 : 1);
            }
        for (auto& r : w) for (float& v : r) v = (float)(v / sum);
    }
};

// Where each picture column lies between two colour samples
struct ChromaMap {
    float t[kWideV] = {};
    int from[kChromaN] = {};   // first column between samples i and i + 1
    ChromaMap() {
        for (int x = kPicW - 1; x >= 0; x--) {
            const float p = std::clamp((x + 0.5f) * kChromaN / kPicW - 0.5f, 0.0f, (float)(kChromaN - 1));
            const int i = std::min((int)p, kChromaN - 2);
            t[x] = p - (float)i;
            from[i] = x;
        }
    }
};

float mean(const float* frame, int row, int from, int to) {
    float s = 0;
    for (int c = from; c < to; c++) s += frame[row * kCols + c];
    return s / (float)(to - from);
}

// nlDeemphasis(), removeGammaY() and removeGammaC() on eight levels less 128
DECT2_SIMD_BODY void deemphasis8(Vec8f& v) {
    Vec8f ax, y, z;
    abs8(ax, v);
    ax *= 2.0f;
    y = ax * 0.5f;
    const Vec8f t = (ax - 96.65f) / 483.50f;
    max8(z, 1.0f - t * t, Vec8f{});
    sqrt8(z, z);
    pick8(y, (Vec8i)(ax <= 224.0f), y, 964.23f - 883.43f * z);
    pick8(y, (Vec8i)(ax <= 512.0f), y, Vec8f{} + 512.0f);
    sign8(v, y, v);
}
DECT2_SIMD_BODY void gammaY8(Vec8f& v) {   // the result has black at 0 and white at 1
    max8(v, v, Vec8f{} - 112.0f);
    min8(v, v, Vec8f{} + 111.0f);
    v = (v + 112.0f) / 223.0f;
    v = 0.6f * v * v + 0.4f * v;
}
DECT2_SIMD_BODY void gammaC8(Vec8f& v) {
    constexpr float a = -48.0f / 11, b = 67.0f / 33;
    Vec8f y, g, z;
    abs8(y, v);
    min8(y, y, Vec8f{} + 112.0f);
    y /= 112.0f;
    max8(z, b * b - 4 * a * (-1.0f / 132 - y), Vec8f{});
    sqrt8(z, z);
    pick8(g, (Vec8i)(y < 47.0f / 264), (z - b) / (2 * a), (33.0f / 31) * (y - 2.0f / 33));
    pick8(g, (Vec8i)(y < 5.0f / 72), 0.6f * y, g);
    sign8(v, 112 * g, v);
}

// Both de-emphasis stages and the gamma for `count` samples of a line. Around them the filter reads 128, for the colour in front the line itself.
DECT2_SIMD_BODY void pictureSpanBody(const float* line, int count, bool chroma, float* out) {
    float tmp[kLumaV + 16] = {};
    for (int i = 0; i < count; i += 8) {
        Vec8f v;
        load8(v, line + i);
        v -= 128.0f;
        deemphasis8(v);
        store8(tmp + 3 + i, v);
    }
    for (int i = 0; i < 3; i++) { tmp[i] = chroma ? line[i - 3] - 128 : 0; }
    for (int i = count; i < count + 13; i++) tmp[3 + i] = 0;
    for (int i = 0; i < count; i += 8) {
        Vec8f v, a, b;
        load8(v, tmp + 3 + i);
        v *= kDeemph[0];
        for (int k = 1; k < 4; k++) {
            load8(a, tmp + 3 + i - k); load8(b, tmp + 3 + i + k);
            v += kDeemph[k] * (a + b);
        }
        if (chroma) gammaC8(v); else gammaY8(v);
        store8(out + i, v);
    }
}
DECT2_AVX2_DISPATCH(void, pictureSpan, (const float* line, int count, bool chroma, float* out), (line, count, chroma, out))

// The missing points of a row: rows[dy + kReach] are the sample rows around it, q the place (0 or 1) of the row's own samples
DECT2_SIMD_BODY void missingBody(const Diamond& d, const float* const* rows, int q, float* out) {
    float s[kReach + 1][kStride];
    for (int dy = 0; dy <= kReach; dy++) {
        const float* up = rows[kReach - dy] - kEdge;
        const float* down = rows[kReach + dy] - kEdge;
        for (int i = 0; i < kStride; i += 8) {
            Vec8f a, b;
            load8(a, up + i);
            if (dy) { load8(b, down + i); a += b; }
            store8(s[dy] + i, a);
        }
    }
    for (int c = 0; c < kLumaN; c += 8) {
        Vec8f v = {}, a, b;
        for (int dy = 0; dy <= kReach; dy++) {
            const float* p = s[dy] + kEdge + c;
            if (dy & 1) {
                load8(a, p);
                v += d.w[dy][0] * a;
                for (int k = 1; 2 * k + dy <= kReach; k++) { load8(a, p - k); load8(b, p + k); v += d.w[dy][k] * (a + b); }
            } else
                for (int k = 0; 2 * k + 1 + dy <= kReach; k++) { load8(a, p - k - q); load8(b, p + k + 1 - q); v += d.w[dy][k] * (a + b); }
        }
        store8(out + c, v);
    }
}
DECT2_AVX2_DISPATCH(void, missing, (const Diamond& d, const float* const* rows, int q, float* out), (d, rows, q, out))

// How much two pairs of samples differ, the larger of the two
DECT2_SIMD_BODY void changeBody(const float* a, const float* b, const float* c, const float* d, float* out) {
    for (int i = 0; i < kLumaN; i += 8) {
        Vec8f p, q, r, s;
        load8(p, a + i); load8(q, b + i); load8(r, c + i); load8(s, d + i);
        abs8(p, p - q); abs8(r, r - s);
        max8(p, p, r);
        store8(out + i, p);
    }
}
DECT2_AVX2_DISPATCH(void, change, (const float* a, const float* b, const float* c, const float* d, float* out), (a, b, c, d, out))

// Blends the other frame's samples in where nothing moves; m are the three rows of change() around this one (levels / 223), null = all still
DECT2_SIMD_BODY void blendBody(const float* const* m, const float* other, float* v) {
    float s[kLumaV + 16];
    if (m) {
        for (int i = 0; i < kLumaN; i += 8) {
            Vec8f a, b, c;
            load8(a, m[0] + i); load8(b, m[1] + i); load8(c, m[2] + i);
            store8(s + 1 + i, a + b + c);
        }
        s[0] = s[1];
        s[kLumaN + 1] = s[kLumaN];
    }
    for (int i = 0; i < kLumaN; i += 8) {
        Vec8f x, o;
        load8(x, v + i); load8(o, other + i);
        if (m) {
            Vec8f a, b, c, k;
            load8(a, s + i); load8(b, s + i + 1); load8(c, s + i + 2);
            k = (kMovingAbove - (a + b + c) * (223.0f / 9)) * (1 / (kMovingAbove - kStillBelow));
            max8(k, k, Vec8f{});
            min8(k, k, Vec8f{} + 1.0f);
            x += k * (o - x);
        } else x = o;
        store8(v + i, x);
    }
}
DECT2_AVX2_DISPATCH(void, blend, (const float* const* m, const float* other, float* v), (m, other, v))

// 748 to 1122 points, cubic: e and o are the even and odd points with one mirrored point on either side
DECT2_SIMD_BODY void widenBody(const float* e, const float* o, float* out) {
    float b[kLumaV], c[kLumaV];
    for (int i = 0; i < kLumaN; i += 8) {
        Vec8f o0, e1, o1, e2, o2;
        load8(o0, o + i - 1); load8(e1, e + i); load8(o1, o + i); load8(e2, e + i + 1); load8(o2, o + i + 1);
        constexpr float w0 = -1.0f / 27, w1 = 1.0f / 3, w2 = 7.0f / 9, w3 = -2.0f / 27;   // the cubic at 2/3; mirrored at 1/3
        store8(b + i, w0 * o0 + w1 * e1 + w2 * o1 + w3 * e2);
        store8(c + i, w3 * e1 + w2 * o1 + w1 * e2 + w0 * o2);
    }
    for (int i = 0; i < kLumaN; i++) { out[3 * i] = e[i]; out[3 * i + 1] = b[i]; out[3 * i + 2] = c[i]; }
}
DECT2_AVX2_DISPATCH(void, widen, (const float* e, const float* o, float* out), (e, o, out))

DECT2_SIMD_BODY void widenChromaBody(const ChromaMap& m, const float* in, float* out) {
    for (int i = 0; i + 1 < kChromaN; i++) {   // at most 18 columns; what a piece writes too far, the next one overwrites
        const float a = in[i], d = in[i + 1] - in[i];
        for (int k = 0; k < 24; k += 8) {
            Vec8f t;
            load8(t, m.t + m.from[i] + k);
            store8(out + m.from[i] + k, a + d * t);
        }
    }
}
DECT2_AVX2_DISPATCH(void, widenChroma, (const ChromaMap& m, const float* in, float* out), (m, in, out))

DECT2_SIMD_BODY void channel8(Vec8i& r, Vec8f v) {
    max8(v, v, Vec8f{});
    min8(v, v, Vec8f{} + 1.0f);
    r = __builtin_convertvector(v * 255.0f + 0.5f, Vec8i);
}
// One picture row; the colour difference that the row does not carry is the mean of up and down
DECT2_SIMD_BODY void coloursBody(const float* luma, const float* own, const float* up, const float* down, bool ownIsR, uint8_t* rgba) {
    uint8_t last[32];
    for (int x = 0; x < kPicW; x += 8) {
        Vec8f y, a, b, c;
        load8(y, luma + x); load8(a, own + x); load8(b, up + x); load8(c, down + x);
        b = 0.5f * (b + c);
        const Vec8f red = y + (kPrScale / kChromaSpan) * (ownIsR ? a : b), blue = y + (kPbScale / kChromaSpan) * (ownIsR ? b : a);
        Vec8i r, g, bl;
        channel8(r, red); channel8(g, (y - kYr * red - kYb * blue) * (1 / kYg)); channel8(bl, blue);
        const Vec8i px = r | g << 8 | bl << 16 | (int32_t)0xff000000;
        if (x + 8 <= kPicW) std::memcpy(rgba + 4 * x, &px, 32);
        else { std::memcpy(last, &px, 32); std::memcpy(rgba + 4 * x, last, 4 * (size_t)(kPicW - x)); }
    }
}
DECT2_AVX2_DISPATCH(void, colours, (const float* luma, const float* own, const float* up, const float* down, bool ownIsR, uint8_t* rgba),
                    (luma, own, up, down, ownIsR, rgba))

} // namespace

FrameCheck restoreLevels(float* frame) {
    FrameCheck r;
    // a few samples inside each reference, clear of the edges
    const float white = mean(frame, 0, kRefFrom + 8, kRefTo - 8);
    const float black = mean(frame, 1, kRefFrom + 8, kRefTo - 8);
    const float clamp = 0.5f * (mean(frame, kClampRow[0], kClampFrom + 8, kClampTo - 8) + mean(frame, kClampRow[1], kClampFrom + 8, kClampTo - 8));
    if (white - black > 60) {
        const float x[3] = {black, clamp, white}, y[3] = {16, 128, 239};
        const float mx = (x[0] + x[1] + x[2]) / 3, my = (y[0] + y[1] + y[2]) / 3;
        float sxx = 0, sxy = 0;
        for (int i = 0; i < 3; i++) { sxx += (x[i] - mx) * (x[i] - mx); sxy += (x[i] - mx) * (y[i] - my); }
        const float a = sxy / sxx, b = my - a * mx;
        for (int i = 0; i < kFrameSamples; i++) frame[i] = a * frame[i] + b;
        r.levelsOk = true;
    }
    r.pulseOk = mean(frame, 0, kPulseFrom + 4, kPulseTo - 4) - mean(frame, 1, kPulseFrom + 4, kPulseTo - 4) > 100;
    return r;
}

PictureDecoder::PictureDecoder() = default;

// The planes are taken with the first frame: every receiver of the program has this decoder, and nearly none sees MUSE
void PictureDecoder::allocate() {
    luma_.assign((size_t)(kFieldRows + 2 * kReach) * kStride, 0.0f);
    chroma_.assign((size_t)kFieldRows * kChromaStride, 0.0f);
    motion_.assign((size_t)kFieldRows * kStride, 0.0f);
}

void PictureDecoder::reset() {
    for (auto& p : past_)
        for (Stored& s : p) s.valid = false;
}

void PictureDecoder::decode(const float* frame, const Control control[2], uint8_t* rgba) {
    if (motion_.empty()) allocate();
    static const Diamond diamond;
    static const ChromaMap chromaMap;
    for (int f = 0; f < 2; f++) {
        const Control& ctl = control[f];
        const int phase = ctl.yPhase >= 0 ? ctl.yPhase : f;
        const int cphase = ctl.cFramePhase >= 0 ? ctl.cFramePhase : 0;
        // sample c of row r lies at grid point 2 c + place(r)
        auto place = [phase](int r) { return (phase + r + 1) & 1; };
        // luma_ has kReach rows of margin above and below
        auto rowOf = [](std::vector<float>& v, int r) { return v.data() + (size_t)(r + kReach) * kStride + kEdge; };
        for (int r = 0; r < kFieldRows; r++) {
            float* row = rowOf(luma_, r);
            pictureSpan(frame + (kLumaRow[f] + r) * kCols + kLumaCol, kLumaN, false, row);
            // mirrored margins; a mirrored column keeps its parity, so it holds a sample exactly where the quincunx wants one
            const int q = place(r);
            for (int k = 1; k <= 3; k++) row[-k] = row[k - q];
            for (int k = 0; k < 10; k++) row[kLumaN + k] = row[kLumaN - 1 - k - q];
            pictureSpan(frame + (kChromaRow[f] + r) * kCols + kChromaCol, kChromaN, true, chroma_.data() + (size_t)r * kChromaStride + kEdge);
        }
        for (int m = 1; m <= kReach; m++) {
            std::memcpy(rowOf(luma_, -m) - kEdge, rowOf(luma_, m) - kEdge, kStride * sizeof(float));
            std::memcpy(rowOf(luma_, kFieldRows - 1 + m) - kEdge, rowOf(luma_, kFieldRows - 1 - m) - kEdge, kStride * sizeof(float));
        }

        // still areas: take the missing points from the same field one frame ago
        Stored& one = past_[f][0];
        Stored& two = past_[f][1];
        Stored& three = past_[f][2];
        const bool still = ctl.motion == 1 || ctl.still == 1;
        const bool detect = two.valid && two.phase == phase && three.valid && three.phase == one.phase;
        const bool mix = one.valid && one.phase != phase && ctl.motion < 3 && (still || detect);
        if (mix && !still)
            for (int r = 0; r < kFieldRows; r++)
                change(rowOf(luma_, r), rowOf(two.samples, r), rowOf(one.samples, r), rowOf(three.samples, r), &motion_[(size_t)r * kStride]);

        float points[kLumaV + 16], luma[kWideV], wide[3][kWideV];
        // the colour rows r - 1, r and r + 1, each widened once
        auto colourRow = [&](int r) { return wide[(r + 3) % 3]; };
        auto widenRow = [&](int r) { widenChroma(chromaMap, chroma_.data() + (size_t)r * kChromaStride + kEdge, colourRow(r)); };
        widenRow(0);
        for (int r = 0; r < kFieldRows; r++) {
            const int q = place(r);
            const float* rows[2 * kReach + 1];
            for (int k = -kReach; k <= kReach; k++) rows[k + kReach] = rowOf(luma_, r + k);
            float* miss = points + 8;
            missing(diamond, rows, q, miss);
            if (mix) {
                const float* m[3];
                for (int k = -1; k <= 1; k++) m[k + 1] = &motion_[(size_t)std::clamp(r + k, 0, kFieldRows - 1) * kStride];
                blend(still ? nullptr : m, rowOf(one.samples, r), miss);   // its sample c lies at the missing point c
            }
            // the points beside the edges, mirrored: the missing ones have the other place
            miss[-1] = miss[q];
            for (int k = 0; k < 8; k++) miss[kLumaN + k] = miss[kLumaN - 1 - k - (1 - q)];
            const float* have = rows[kReach];
            widen(q ? miss : have, q ? have : miss, luma);

            if (r + 1 < kFieldRows) widenRow(r + 1);
            const int up = r > 0 ? r - 1 : r + 1, down = r + 1 < kFieldRows ? r + 1 : r - 1;
            colours(luma, colourRow(r), colourRow(up), colourRow(down), ((r + cphase) & 1) == 0, rgba + (size_t)(2 * r + f) * kPicW * 4);
        }
        std::swap(two, three);
        std::swap(one, two);
        one.samples = luma_;
        one.phase = phase;
        one.valid = true;
    }
}

} // namespace dect2::muse
