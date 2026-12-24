// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PALplus: see atv_palplus.h. The filters are those of ETS 300 731, annex A (encoder) and annex D (decoder).
#include "dect2/atv/atv_palplus.h"
#include "atv_dsp.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
using namespace atvdsp;

namespace {

constexpr int R = kPlusRows;
constexpr double kHelperPeak = 109.0, kLumaSteps = 219.0;      // the helper's range and that of the luminance in 8-bit steps
constexpr double kHelperVolt = 150.0 / 700.0;                  // the helper's peak in composite units (white 1)
constexpr double k135 = 13.5e6, k675 = 6.75e6, k27 = 27e6;

// ---- the vertical filters: taps from line `from` of the group of four (or three) lines
struct Taps { int from, n; int c[7]; };
struct Bank {
    Taps box[3], helper;                                       // encoder, of 128
    Taps join[4]; int hFrom[4], hN[4], hC[4][2];               // decoder, of 64: from the letterbox lines and from the helper lines
};
// the first field in camera mode, and the lines of the whole frame in film mode
const Bank kBankA = {
    {{-3, 7, {3, -8, 15, 108, 15, -8, 3}}, {-2, 7, {1, 0, -10, 93, 56, -15, 3}}, {0, 7, {3, -15, 56, 93, -10, 0, 1}}},
    {0, 5, {9, -31, 44, -31, 9}},
    {{-2, 5, {2, -6, 72, -6, 2}}, {0, 4, {10, 62, -10, 2}}, {-1, 6, {1, -6, 37, 37, -6, 1}}, {0, 4, {2, -10, 62, 10}}},
    {-1, 0, 0, 0}, {2, 1, 1, 1}, {{17, 17}, {-62, 0}, {90, 0}, {-62, 0}}};
// the second field in camera mode
const Bank kBankB = {
    {{-3, 7, {2, -4, 1, 104, 35, -13, 3}}, {-1, 6, {2, -14, 76, 76, -14, 2}}, {0, 7, {3, -13, 35, 104, 1, -4, 2}}},
    {-1, 6, {2, -19, 41, -41, 19, -2}},
    {{-2, 5, {1, 1, 69, -9, 2}}, {-1, 5, {-3, 24, 51, -9, 1}}, {-1, 5, {1, -9, 51, 24, -3}}, {0, 5, {2, -9, 69, 1, 1}}},
    {-1, 0, 0, 0}, {2, 1, 1, 2}, {{-5, -38}, {82, 0}, {-82, 0}, {38, 5}}};

// Colour: 288 -> 215 lines a field (camera), the frame's 576 -> 215 the same for both fields (film), and 215 -> 288 in the receiver
const Taps kUvCamera[2][3] = {{{-1, 3, {24, 80, 24}}, {0, 4, {6, 74, 51, -3}}, {1, 4, {-3, 51, 74, 6}}},
                              {{-1, 4, {15, 79, 40, -6}}, {0, 4, {1, 63, 63, 1}}, {1, 4, {-6, 40, 79, 15}}}};      // of 128
const Taps kUvFilm[3] = {{0, 5, {16, 64, 96, 64, 16}}, {3, 5, {28, 83, 94, 47, 4}}, {5, 5, {4, 47, 94, 83, 28}}};       // of 256, frame lines
const Taps kUvJoin[2][4] = {{{-1, 3, {30, 68, 30}}, {-1, 4, {-10, 62, 74, 2}}, {0, 4, {-12, 76, 76, -12}}, {1, 4, {2, 74, 62, -10}}},
                            {{-2, 4, {-8, 49, 72, 15}}, {-1, 4, {-12, 72, 76, -8}}, {0, 4, {-8, 76, 72, -12}}, {1, 4, {15, 72, 49, -8}}}};   // of 128

inline void addRow(float* __restrict d, const float* __restrict s, float c, int n) { for (int i = 0; i < n; i++) d[i] += c * s[i]; }

// Letterbox line m of a field (0 .. 215) lives in row 36 + m; line 0 of the first field and 215 of the second are not sent
inline int boxRow(int m) { return 36 + m; }
inline bool boxSent(int f, int m) { return f == 0 ? m >= 1 && m <= 215 : m >= 0 && m <= 214; }
inline int helperRowOf(int f, int n) { return (f == 0 ? 1 : 0) + n + (n > 35 ? 215 : 0); }

// ---- horizontal filters: symmetric, the edge samples repeated
struct Fir {
    std::vector<float> h;                                       // the centre, then one side
    void set(std::vector<float> full) { const size_t m = full.size() / 2; h.assign(full.begin() + (std::ptrdiff_t)m, full.end()); }
    void run(const float* x, int n, float* __restrict out, std::vector<float>& pad) const {
        const int m = (int)h.size() - 1;
        pad.resize((size_t)(n + 2 * m));
        for (int i = 0; i < m; i++) { pad[(size_t)i] = x[0]; pad[(size_t)(n + m + i)] = x[n - 1]; }
        std::memcpy(&pad[(size_t)m], x, sizeof(float) * (size_t)n);
        const float* __restrict c = &pad[(size_t)m];
        for (int i = 0; i < n; i++) out[i] = h[0] * c[i];
        for (int k = 1; k <= m; k++) { const float hk = h[(size_t)k]; for (int i = 0; i < n; i++) out[i] += hk * (c[i - k] + c[i + k]); }
    }
};

// every second pixel -> every pixel
void doubleRow(const float* s, int n, float* d) {
    for (int i = 0; i < n; i++) {
        const float a = s[std::max(0, i - 1)], b = s[i], c = s[std::min(n - 1, i + 1)], e = s[std::min(n - 1, i + 2)];
        d[2 * i] = b; d[2 * i + 1] = 0.5625f * (b + c) - 0.0625f * (a + e);
    }
}

const std::vector<double> kSplitTaps = {114, 79, 13, -21, -10, 7, 7, -2, -2};           // Y_BSPLIT, 13.5 MHz
const std::vector<double> kUvLpf = {122, 77, 5, -16, -3, 4, 1, -1};                     // ENC_UV_LPF, 6.75 MHz
const std::vector<double> kMotionLpf = {56, 49, 35, 18, 5, -3, -4};                     // the motion detector's, 6.75 MHz
const std::vector<double> kHelperUp = {152, 129, 77, 18, -20, -28, -15, 4, 13, 10, 1, -5, -5, -2, 1, 2};   // 27 MHz from here on
const std::vector<double> kHelperPre = {86, 79, 61, 38, 15, -2, -9, -8, -2, 5, 10, 11, 9, 5, 1};
const std::vector<double> kHelperPost = {170, 140, 71, 2, -31, -27, -3, 15, 14, 1, -9, -9, -2, 4, 5};
const std::vector<double> kHelperDec = {190, 104, -24, -38, 4, 5, -11, -7};             // DEC_BB_POST_MOD_LPF_ISS, 13.5 MHz

// ---- Colour Plus, what both sides share: the pairs of lines, the averages and the motion
struct Pairs { int count, row0[2]; };                          // pair p: row0[0] + p of the first field and row0[1] + p of the second (312 lines apart)
constexpr Pairs kBoxPairs = {215, {37, 36}}, kFullPairs = {287, {1, 0}};

struct Motion {
    int cw = 0;
    Fir lpf;
    std::vector<float> now[2], was[2], m, pad, t;              // the averaged colour of each pair, filtered and averaged with the line before; motion M
    bool have = false;
    int havePairs = 0;
    void init(int c, double rate2) { cw = c; lpf.set(plusTapsAt(kMotionLpf, k675, rate2)); }
    // u, v: the averaged colour, one row of cw a pair. Leaves M (0 .. 15) in m; a first picture has none.
    void run(const std::vector<float>& u, const std::vector<float>& v, int pairs) {
        const size_t n = (size_t)pairs * (size_t)cw;
        m.assign(n, 0.f); t.resize((size_t)cw);
        for (int c = 0; c < 2; c++) {
            const std::vector<float>& s = c ? v : u;
            now[c].resize(n);
            for (int p = pairs - 1; p >= 0; p--) lpf.run(&s[(size_t)p * cw], cw, &now[c][(size_t)p * cw], pad);
            for (int p = pairs - 1; p > 0; p--) for (int i = 0; i < cw; i++) now[c][(size_t)p * cw + i] = 0.5f * (now[c][(size_t)p * cw + i] + now[c][(size_t)(p - 1) * cw + i]);
        }
        if (have && havePairs == pairs)
            for (size_t i = 0; i < n; i++) {
                // 8-bit steps of CB and CR
                const float cb = std::min(31.f, 256.4f * std::fabs(now[0][i] - was[0][i])) * (11.f / 16), cr = std::min(15.f, 182.2f * std::fabs(now[1][i] - was[1][i]));
                const float x = std::max(cb, cr) + (5.f / 16) * std::min(cb, cr);
                m[i] = (float)(int)(std::min(15.f, x) + 0.5f);
            }
        was[0].swap(now[0]); was[1].swap(now[1]);
        have = true; havePairs = pairs;
    }
};

void averagePairs(const std::vector<float> src[2], int w, const Pairs& P, std::vector<float>& out) {
    out.resize((size_t)P.count * (size_t)w);
    for (int p = 0; p < P.count; p++) {
        const float* a = &src[0][(size_t)(P.row0[0] + p) * w]; const float* b = &src[1][(size_t)(P.row0[1] + p) * w];
        float* o = &out[(size_t)p * w];
        for (int i = 0; i < w; i++) o[i] = 0.5f * (a[i] + b[i]);
    }
}

// the level of the fine luminance at the pixels: steps of a quarter, full below `knee` - 1, none from `knee` on
void levelRow(const float* m, int cw, float knee, float* out) {
    for (int i = 0; i < cw; i++) {
        const float a = m[i], b = 0.5f * (m[i] + m[std::min(cw - 1, i + 1)]);
        out[2 * i] = std::min(1.f, std::max(0.f, knee - a)); out[2 * i + 1] = std::min(1.f, std::max(0.f, knee - b));
    }
}

} // namespace

// ------------------------------------------------------------------------------------------------ the format
PlusRow plusRowKind(int f, int k) {
    if (plusHelperIndex(f, k) >= 0) return PlusRow::Helper;
    return k >= 36 && boxSent(f, k - 36) ? PlusRow::Picture : PlusRow::Blank;
}
int plusHelperIndex(int f, int k) {
    const int j = k - (f == 0 ? 1 : 0);
    if (j >= 0 && j <= 35) return j;
    return j >= 251 && j <= 286 ? j - 215 : -1;
}

namespace { constexpr double kP1 = 0.0010, kP2 = 0.9977126, kP3 = 0.07477, kP4 = 0.79981; }
double plusCompand(double x, bool film) {
    const double a = std::fabs(x) / kHelperPeak;
    if (a <= 0.04) return 0;
    const double y = (std::pow((a + kP3) / (kP4 + kP3), kP1) - kP2) / (1 - kP2) * (film ? 2 : 1);
    return std::copysign(kHelperPeak * std::min(1.0, y), x);
}
double plusExpand(double y, bool film) {
    const double a = std::fabs(y) / kHelperPeak / (film ? 2 : 1);
    if (a <= 0.12) return 0;
    const double x = std::pow(a * (1 - kP2) + kP2, 1 / kP1) * (kP4 + kP3) - kP3;
    return std::copysign(kHelperPeak * std::min(0.8, x), y);
}

std::vector<float> plusTapsAt(const std::vector<double>& half, double from, double to) {
    // the taps are samples of a response that ends at from / 2: a sum of sinc functions gives it between them
    const double r = from / to;
    const int m = (int)std::ceil(((double)half.size() + 0.5) / r);
    std::vector<double> h((size_t)(2 * m + 1));
    double sum = 0;
    for (int k = -m; k <= m; k++) {
        double s = 0;
        for (int i = -(int)half.size() + 1; i < (int)half.size(); i++) {
            const double x = k * r - i;
            s += half[(size_t)std::abs(i)] * (std::fabs(x) < 1e-9 ? 1.0 : std::sin(kPi * x) / (kPi * x));
        }
        h[(size_t)(k + m)] = s; sum += s;
    }
    std::vector<float> o(h.size());
    for (size_t i = 0; i < h.size(); i++) o[i] = (float)(h[i] / sum);
    return o;
}

// ------------------------------------------------------------------------------------------------ luminance: 576 lines <-> letterbox and helper
void plusSplitLuma(const float* const src[2], int w, bool film, float* const box[2], float* const helper[2]) {
    const size_t bytes = sizeof(float) * (size_t)w;
    if (film) {
        auto in = [&](int s) -> const float* { return s < 0 || s >= 2 * R ? nullptr : src[s & 1] + (size_t)(s >> 1) * w; };
        for (int g = 0; g < 144; g++) {
            for (int j = 0; j < 3; j++) {
                const int l = 3 * g + j, f = l & 1, m = l >> 1;
                if (!boxSent(f, m)) continue;
                float* o = box[f] + (size_t)boxRow(m) * w; std::memset(o, 0, bytes);
                const Taps& t = kBankA.box[j];
                for (int i = 0; i < t.n; i++) if (const float* s = in(4 * g + t.from + i)) addRow(o, s, (float)t.c[i] / 128, w);
            }
            float* o = helper[g & 1] + (size_t)helperRowOf(g & 1, g >> 1) * w; std::memset(o, 0, bytes);
            const Taps& t = kBankA.helper;
            for (int i = 0; i < t.n; i++) if (const float* s = in(4 * g + t.from + i)) addRow(o, s, (float)t.c[i] / 128, w);
        }
        return;
    }
    for (int f = 0; f < 2; f++) {
        const Bank& B = f ? kBankB : kBankA;
        auto in = [&](int q) -> const float* { return q < 0 || q >= R ? nullptr : src[f] + (size_t)q * w; };
        for (int n = 0; n < 72; n++) {
            for (int j = 0; j < 3; j++) {
                if (!boxSent(f, 3 * n + j)) continue;
                float* o = box[f] + (size_t)boxRow(3 * n + j) * w; std::memset(o, 0, bytes);
                const Taps& t = B.box[j];
                for (int i = 0; i < t.n; i++) if (const float* s = in(4 * n + t.from + i)) addRow(o, s, (float)t.c[i] / 128, w);
            }
            float* o = helper[f] + (size_t)helperRowOf(f, n) * w; std::memset(o, 0, bytes);
            const Taps& t = B.helper;
            for (int i = 0; i < t.n; i++) if (const float* s = in(4 * n + t.from + i)) addRow(o, s, (float)t.c[i] / 128, w);
        }
    }
}

void plusJoinLuma(const float* const box[2], const float* const helper[2], int w, bool film, float* const dst[2]) {
    const size_t bytes = sizeof(float) * (size_t)w;
    auto group = [&](const Bank& B, int g, auto lineOf, auto helpOf, auto outOf) {
        for (int q = 0; q < 4; q++) {
            float* o = outOf(4 * g + q); std::memset(o, 0, bytes);
            const Taps& t = B.join[q];
            for (int i = 0; i < t.n; i++) if (const float* s = lineOf(3 * g + t.from + i)) addRow(o, s, (float)t.c[i] / 64, w);
            for (int i = 0; i < B.hN[q]; i++) if (const float* s = helpOf(g + B.hFrom[q] + i)) addRow(o, s, (float)B.hC[q][i] / 64, w);
        }
    };
    if (film) {
        for (int g = 0; g < 144; g++)
            group(kBankA, g, [&](int l) -> const float* { return l < 0 || !boxSent(l & 1, l >> 1) ? nullptr : box[l & 1] + (size_t)boxRow(l >> 1) * w; },
                  [&](int h) -> const float* { return h < 0 || h > 143 ? nullptr : helper[h & 1] + (size_t)helperRowOf(h & 1, h >> 1) * w; },
                  [&](int s) { return dst[s & 1] + (size_t)(s >> 1) * w; });
        return;
    }
    for (int f = 0; f < 2; f++)
        for (int n = 0; n < 72; n++)
            group(f ? kBankB : kBankA, n, [&](int l) -> const float* { return l < 0 || !boxSent(f, l) ? nullptr : box[f] + (size_t)boxRow(l) * w; },
                  [&](int h) -> const float* { return h < 0 || h > 71 ? nullptr : helper[f] + (size_t)helperRowOf(f, h) * w; },
                  [&](int q) { return dst[f] + (size_t)q * w; });
}

// ------------------------------------------------------------------------------------------------ transmitter
struct AtvPlusEncoder::Impl {
    int w, cw;
    double rate;
    bool film = true;
    Fir split, uvLpf;
    Fir up, pre, post;                                         // the helper's path, at 27 MHz
    Motion motion;
    std::vector<float> box[2], hel[2], hf[2], cu[2], cv[2], au, av, pad, t, t2, lum, lvl;
    std::vector<float> compLut[2];
    std::vector<float> a27, b27, c27;

    Impl(int W, double r) : w(W), cw(W / 2), rate(r) {
        split.set(plusTapsAt(kSplitTaps, k135, rate));
        uvLpf.set(plusTapsAt(kUvLpf, k675, rate));
        motion.init(cw, rate / 2);
        up.set(plusTapsAt(kHelperUp, k27, k27)); pre.set(plusTapsAt(kHelperPre, k27, k27)); post.set(plusTapsAt(kHelperPost, k27, k27));
        for (int f = 0; f < 2; f++) {
            box[f].assign((size_t)R * w, 0.f); hel[f] = box[f]; hf[f] = box[f];
            cu[f].assign((size_t)R * cw, 0.f); cv[f] = cu[f];
            compLut[f].resize(4097);
            for (int i = 0; i <= 4096; i++) compLut[f][(size_t)i] = (float)plusCompand(i * kHelperPeak / 4096, f == 1);
        }
    }

    // U or V: filtered to 1.3 MHz and taken at every second pixel, and brought to the lines of the letterbox
    void colour(const float* const src[2], std::vector<float> out[2]) {
        t.assign((size_t)w, 0.f); t2.resize((size_t)w);
        auto finish = [&](float* o) { uvLpf.run(t.data(), w, t2.data(), pad); for (int i = 0; i < cw; i++) o[i] = t2[(size_t)(2 * i)]; };
        for (int p = 0; p < 215; p++) {
            if (film) {
                const Taps& T = kUvFilm[p % 3]; const int s0 = 8 * (p / 3) + T.from;
                std::fill(t.begin(), t.end(), 0.f);
                for (int i = 0; i < T.n; i++) { const int s = s0 + i; if (s < 2 * R) addRow(t.data(), src[s & 1] + (size_t)(s >> 1) * w, (float)T.c[i] / 256, w); }
                float* o = &out[0][(size_t)(kBoxPairs.row0[0] + p) * cw]; finish(o);
                std::memcpy(&out[1][(size_t)(kBoxPairs.row0[1] + p) * cw], o, sizeof(float) * (size_t)cw);
                continue;
            }
            for (int f = 0; f < 2; f++) {
                const int m = p + (f == 0 ? 1 : 0);
                const Taps& T = kUvCamera[f][m % 3]; const int q0 = 4 * (m / 3) + T.from;
                std::fill(t.begin(), t.end(), 0.f);
                for (int i = 0; i < T.n; i++) { const int q = q0 + i; if (q >= 0 && q < R) addRow(t.data(), src[f] + (size_t)q * w, (float)T.c[i] / 128, w); }
                finish(&out[f][(size_t)boxRow(m) * cw]);
            }
        }
    }

    // composite video of a helper signal in b27 (after the compander), n samples at 27 MHz from t0 us: filtered, on the subcarrier, filtered again
    void modulate(int n, double t0, double phase, double fscHz, double u0, double dt, int count, float* out, bool shaped) {
        c27.resize((size_t)n);
        if (shaped) pre.run(b27.data(), n, c27.data(), pad); else std::memcpy(c27.data(), b27.data(), sizeof(float) * (size_t)n);
        const double w0 = 2 * kPi * fscHz / k27;
        double ph = phase + 2 * kPi * fscHz * (t0 - u0) * 1e-6;
        ph -= 2 * kPi * std::floor(ph / (2 * kPi));
        double s = std::sin(ph), c = std::cos(ph); const double sd = std::sin(w0), cd = std::cos(w0);
        const float g = (float)(2 * kHelperVolt / kHelperPeak);
        for (int i = 0; i < n; i++) { c27[(size_t)i] *= g * (float)s; const double s2 = s * cd + c * sd; c = c * cd - s * sd; s = s2; }
        a27.resize((size_t)n);
        post.run(c27.data(), n, a27.data(), pad);
        // to the samples of the line: a windowed sinc over eight samples (nothing here is above 5.5 of the 13.5 MHz)
        const int j0 = std::max(0, (int)std::ceil((t0 - u0) / dt)), j1 = std::min(count, (int)std::floor((t0 + (n - 1) / 27.0 - u0) / dt) + 1);
        for (int j = j0; j < j1; j++) {
            const double x = (u0 + j * dt - t0) * 27.0; const int i0 = (int)std::floor(x);
            double v = 0;
            for (int i = i0 - 3; i <= i0 + 4; i++) {
                if (i < 0 || i >= n) continue;
                const double d = x - i;
                v += a27[(size_t)i] * (std::fabs(d) < 1e-9 ? 1.0 : std::sin(kPi * d) / (kPi * d) * (0.5 + 0.5 * std::cos(kPi * d / 4.5)));
            }
            out[j] += (float)v;
        }
    }
};

AtvPlusEncoder::AtvPlusEncoder(int w, double r) : p_(std::make_unique<Impl>(w, r)) {}
AtvPlusEncoder::~AtvPlusEncoder() = default;

void AtvPlusEncoder::encode(float* const y[2], float* const u[2], float* const v[2], bool film) {
    Impl& s = *p_;
    const int w = s.w, cw = s.cw;
    if (film != s.film) s.motion.have = false;
    s.film = film;
    const float* const ys[2] = {y[0], y[1]}; const float* const us[2] = {u[0], u[1]}; const float* const vs[2] = {v[0], v[1]};
    float* const bx[2] = {s.box[0].data(), s.box[1].data()}; float* const hl[2] = {s.hel[0].data(), s.hel[1].data()};
    plusSplitLuma(ys, w, film, bx, hl);
    s.colour(us, s.cu); s.colour(vs, s.cv);
    // ---- Colour Plus on the letterbox: the averaged colour, its motion, the averaged fine luminance
    const Pairs& P = kBoxPairs;
    averagePairs(s.cu, cw, P, s.au); averagePairs(s.cv, cw, P, s.av);
    s.motion.run(s.au, s.av, P.count);
    for (int f = 0; f < 2; f++)
        for (int p = 0; p < P.count; p++) {
            const size_t o = (size_t)(P.row0[f] + p) * w;
            s.split.run(&s.box[f][o], w, &s.hf[f][o], s.pad);
            for (int i = 0; i < w; i++) { const float lo = s.hf[f][o + (size_t)i]; s.hf[f][o + (size_t)i] = s.box[f][o + (size_t)i] - lo; s.box[f][o + (size_t)i] = lo; }
        }
    static const float kIfa[5] = {59.f / 128, 18.f / 128, -10.f / 128, -6.f / 128, 3.f / 128};
    s.t.resize((size_t)w); s.lvl.assign((size_t)w, 1.f);
    for (int p = 0; p < P.count; p++) {
        std::fill(s.t.begin(), s.t.end(), 0.f);
        // the lines of the frame around the middle of the pair: half a line away on either side, 1.5, 2.5 ...
        for (int i = 0; i < 5; i++) {
            const int above = (i & 1) == 0 ? p - i / 2 : p - (i + 1) / 2, fa = (i & 1) == 0 ? 1 : 0;       // second field, first, second ...
            const int below = (i & 1) == 0 ? p + i / 2 : p + (i + 1) / 2, fb = 1 - fa;
            if (above >= 0) addRow(s.t.data(), &s.hf[fa][(size_t)(P.row0[fa] + above) * w], kIfa[i], w);
            if (below < P.count) addRow(s.t.data(), &s.hf[fb][(size_t)(P.row0[fb] + below) * w], kIfa[i], w);
        }
        const float* m = &s.motion.m[(size_t)p * cw];
        if (!film) levelRow(m, cw, 11.f, s.lvl.data());
        for (int f = 0; f < 2; f++) {
            float* b = &s.box[f][(size_t)(P.row0[f] + p) * w];
            for (int i = 0; i < w; i++) b[i] += s.lvl[(size_t)i] * s.t[(size_t)i];
            float* cu = &s.cu[f][(size_t)(P.row0[f] + p) * cw]; float* cv = &s.cv[f][(size_t)(P.row0[f] + p) * cw];
            for (int i = 0; i < cw; i++) if (film || m[i] <= 13.f) { cu[i] = s.au[(size_t)p * cw + i]; cv[i] = s.av[(size_t)p * cw + i]; }
        }
    }
    for (int f = 0; f < 2; f++)
        for (int k = 0; k < R; k++) {
            float* yo = y[f] + (size_t)k * w; float* uo = u[f] + (size_t)k * w; float* vo = v[f] + (size_t)k * w;
            if (plusRowKind(f, k) != PlusRow::Picture) { std::fill(yo, yo + w, 0.f); std::fill(uo, uo + w, 0.f); std::fill(vo, vo + w, 0.f); continue; }
            std::memcpy(yo, &s.box[f][(size_t)k * w], sizeof(float) * (size_t)w);
            doubleRow(&s.cu[f][(size_t)k * cw], cw, uo); doubleRow(&s.cv[f][(size_t)k * cw], cw, vo);
        }
}

void AtvPlusEncoder::helperLine(int field, int k, double phase, double fscHz, double startUs, double activeUs, double earlyUs, double u0, double dt, int count, float* out) {
    Impl& s = *p_;
    if (plusHelperIndex(field, k) < 0) return;
    const float* h = &s.hel[field][(size_t)k * s.w];
    const double t0 = startUs - 1.0;
    const int n = (int)std::lround((activeUs + 2.0) * 27);
    const double pxPerUs = s.w / activeUs;
    // the row at 27 MHz (nothing outside the active line), its bandwidth limited, companded
    s.a27.assign((size_t)n, 0.f); s.b27.resize((size_t)n);
    for (int i = 0; i < n; i++) {
        const double x = (t0 + i / 27.0 + earlyUs - startUs) * pxPerUs - 0.5; const int x0 = (int)std::floor(x);
        if (x0 < -4 || x0 > s.w + 3) continue;
        double v = 0;
        for (int q = std::max(0, x0 - 3); q <= std::min(s.w - 1, x0 + 4); q++) {
            const double d = x - q;
            v += h[q] * (std::fabs(d) < 1e-9 ? 1.0 : std::sin(kPi * d) / (kPi * d) * (0.5 + 0.5 * std::cos(kPi * d / 4.5)));
        }
        s.a27[(size_t)i] = (float)v;
    }
    s.up.run(s.a27.data(), n, s.b27.data(), s.pad);
    const std::vector<float>& lut = s.compLut[s.film ? 1 : 0];
    for (int i = 0; i < n; i++) {
        const float x = s.b27[(size_t)i] * (float)kLumaSteps, a = std::min((float)kHelperPeak, std::fabs(x)) * (float)(4096 / kHelperPeak);
        s.b27[(size_t)i] = std::copysign(lut[(size_t)(int)(a + 0.5f)], x);
    }
    s.modulate(n, t0, phase, fscHz, u0, dt, count, out, true);
}

void AtvPlusEncoder::referenceBurst(double phase, double fscHz, double u0, double dt, int count, float* out) {
    Impl& s = *p_;
    const double from = 51.0, to = from + 48 / fscHz * 1e6, t0 = from - 1.0;
    const int n = (int)std::lround((to - from + 2.0) * 27);
    s.b27.resize((size_t)n);
    for (int i = 0; i < n; i++) {
        const double t = t0 + i / 27.0;
        auto edge = [](double x) { const double e = x / 0.42; return e <= -0.5 ? 0.0 : e >= 0.5 ? 1.0 : 0.5 + 0.5 * std::sin(kPi * e); };   // 250 ns from 10 to 90 %
        s.b27[(size_t)i] = (float)(-kHelperPeak * (edge(t - from) - edge(t - to)));
    }
    s.modulate(n, t0, phase, fscHz, u0, dt, count, out, false);
}

// ------------------------------------------------------------------------------------------------ receiver
struct AtvPlusDecoder::Impl {
    int w, cw;
    double rate;
    Fir split;
    Motion motion;
    std::vector<float> in[2], cu[2], cv[2], hel[2];            // what came
    std::vector<float> bx[2], bu[2], bv[2], hx[2];             // after Colour Plus and the expander
    std::vector<float> oy[2], ou[2], ov[2];                    // the picture
    std::vector<float> hf, au, av, pad, t, lvl, expLut[2];
    std::vector<uint8_t> have[2];
    float moving = 0;

    Impl(int W, double r) : w(W), cw(W / 2), rate(r) {
        split.set(plusTapsAt(kSplitTaps, k135, rate));
        motion.init(cw, rate / 2);
        for (int f = 0; f < 2; f++) {
            in[f].assign((size_t)R * w, 0.f); hel[f] = in[f]; bx[f] = in[f]; hx[f] = in[f]; oy[f] = in[f];
            cu[f].assign((size_t)R * cw, 0.f); cv[f] = cu[f]; bu[f] = cu[f]; bv[f] = cu[f]; ou[f] = cu[f]; ov[f] = cu[f];
            have[f].assign(R, 0);
            expLut[f].resize(4097);
            for (int i = 0; i <= 4096; i++) expLut[f][(size_t)i] = (float)(plusExpand(i * kHelperPeak / 4096, f == 1) / kLumaSteps);
        }
    }

    void colourPlus(const Pairs& P, bool film) {
        averagePairs(cu, cw, P, au); averagePairs(cv, cw, P, av);
        motion.run(au, av, P.count);
        hf.assign((size_t)P.count * w, 0.f); t.resize((size_t)w);
        for (int f = 0; f < 2; f++)
            for (int p = 0; p < P.count; p++) {
                const size_t o = (size_t)(P.row0[f] + p) * w;
                float* lo = &bx[f][o]; const float* x = &in[f][o]; float* h = &hf[(size_t)p * w];
                split.run(x, w, lo, pad);
                for (int i = 0; i < w; i++) h[i] += 0.5f * (x[i] - lo[i]);
            }
        // the first and the last line of a full picture have no partner: only their coarse part is free of colour
        if (P.count == kFullPairs.count) { split.run(&in[0][0], w, &bx[0][0], pad); split.run(&in[1][(size_t)(R - 1) * w], w, &bx[1][(size_t)(R - 1) * w], pad); }
        size_t mv = 0;
        lvl.assign((size_t)w, 1.f);
        for (int p = 0; p < P.count; p++) {
            const float* m = &motion.m[(size_t)p * cw];
            if (!film) levelRow(m, cw, 13.f, lvl.data());
            for (int f = 0; f < 2; f++) {
                // the average sits between the two lines of the pair: each takes it back to its own place
                std::fill(t.begin(), t.end(), 0.f);
                const int nearBy = f == 0 ? p + 1 : p - 1, farBy = f == 0 ? p - 1 : p + 1;
                addRow(t.data(), &hf[(size_t)p * w], 7.f / 8, w);
                if (nearBy >= 0 && nearBy < P.count) addRow(t.data(), &hf[(size_t)nearBy * w], 2.f / 8, w);
                if (farBy >= 0 && farBy < P.count) addRow(t.data(), &hf[(size_t)farBy * w], -1.f / 8, w);
                float* y = &bx[f][(size_t)(P.row0[f] + p) * w];
                for (int i = 0; i < w; i++) y[i] += lvl[(size_t)i] * t[(size_t)i];
                const size_t c = (size_t)(P.row0[f] + p) * cw, a = (size_t)p * cw;
                for (int i = 0; i < cw; i++) {
                    const bool avg = film || m[i] <= 13.f;
                    bu[f][c + (size_t)i] = avg ? au[a + (size_t)i] : cu[f][c + (size_t)i];
                    bv[f][c + (size_t)i] = avg ? av[a + (size_t)i] : cv[f][c + (size_t)i];
                    mv += !avg;
                }
            }
        }
        moving = (float)mv / (float)(2 * (size_t)P.count * (size_t)cw);
    }

    void joinColour(const std::vector<float> src[2], std::vector<float> dst[2]) {
        for (int f = 0; f < 2; f++)
            for (int k = 0; k < R; k++) {
                float* o = &dst[f][(size_t)k * cw]; std::fill(o, o + cw, 0.f);
                const Taps& T = kUvJoin[f][k & 3]; const int m0 = 3 * (k >> 2) + T.from;
                for (int i = 0; i < T.n; i++) if (m0 + i >= 0 && boxSent(f, m0 + i)) addRow(o, &src[f][(size_t)boxRow(m0 + i) * cw], (float)T.c[i] / 128, cw);
            }
    }
};

AtvPlusDecoder::AtvPlusDecoder(int w, double r) : p_(std::make_unique<Impl>(w, r)) {}
AtvPlusDecoder::~AtvPlusDecoder() = default;

void AtvPlusDecoder::row(int f, int k, const float* y, const float* u, const float* v) {
    if (f < 0 || f > 1 || k < 0 || k >= R) return;
    Impl& s = *p_;
    std::memcpy(&s.in[f][(size_t)k * s.w], y, sizeof(float) * (size_t)s.w);
    std::memcpy(&s.cu[f][(size_t)k * s.cw], u, sizeof(float) * (size_t)s.cw);
    std::memcpy(&s.cv[f][(size_t)k * s.cw], v, sizeof(float) * (size_t)s.cw);
    s.have[f][(size_t)k] = 1;
}

void AtvPlusDecoder::helperRow(int f, int k, const float* h) {
    if (f < 0 || f > 1 || k < 0 || k >= R) return;
    Impl& s = *p_;
    std::memcpy(&s.hel[f][(size_t)k * s.w], h, sizeof(float) * (size_t)s.w);
    s.have[f][(size_t)k] = 1;
}

bool AtvPlusDecoder::decode(int flags, float helperGain) {
    Impl& s = *p_;
    const bool film = flags & kPlusFilm, plus = flags & kPlusColour, helper = flags & kPlusHelper;
    int got = 0, want = 0;
    for (int f = 0; f < 2; f++)
        for (int k = 0; k < R; k++) {
            if (helper && plusRowKind(f, k) == PlusRow::Blank) continue;
            want++; got += s.have[f][(size_t)k];
        }
    for (int f = 0; f < 2; f++) std::fill(s.have[f].begin(), s.have[f].end(), (uint8_t)0);
    if (got * 10 < want * 9) { s.motion.have = false; return false; }
    for (int f = 0; f < 2; f++) { s.bx[f] = s.in[f]; s.bu[f] = s.cu[f]; s.bv[f] = s.cv[f]; }
    s.moving = 0;
    if (plus) s.colourPlus(helper ? kBoxPairs : kFullPairs, film);
    if (!helper) {                                             // Colour Plus on a full picture: the lines are what they are
        for (int f = 0; f < 2; f++) { s.oy[f] = s.bx[f]; s.ou[f] = s.bu[f]; s.ov[f] = s.bv[f]; }
        return true;
    }
    const std::vector<float>& lut = s.expLut[film ? 1 : 0];
    for (int f = 0; f < 2; f++)
        for (int n = 0; n < 72; n++) {
            const size_t o = (size_t)helperRowOf(f, n) * s.w;
            for (int i = 0; i < s.w; i++) {
                const float x = s.hel[f][o + (size_t)i];
                s.hx[f][o + (size_t)i] = helperGain * std::copysign(lut[(size_t)(int)(std::min(1.f, std::fabs(x)) * 4096.f + 0.5f)], x);
            }
        }
    const float* const b[2] = {s.bx[0].data(), s.bx[1].data()}; const float* const h[2] = {s.hx[0].data(), s.hx[1].data()};
    float* const d[2] = {s.oy[0].data(), s.oy[1].data()};
    plusJoinLuma(b, h, s.w, film, d);
    s.joinColour(s.bu, s.ou); s.joinColour(s.bv, s.ov);
    return true;
}

const float* AtvPlusDecoder::y(int f, int k) const { return &p_->oy[f][(size_t)k * p_->w]; }
const float* AtvPlusDecoder::u(int f, int k) const { return &p_->ou[f][(size_t)k * p_->cw]; }
const float* AtvPlusDecoder::v(int f, int k) const { return &p_->ov[f][(size_t)k * p_->cw]; }
float AtvPlusDecoder::movingShare() const { return p_->moving; }

std::vector<float> plusHelperKernel(double rate, int phases, int& taps) {
    // a low-pass up to 3 MHz that is gone at the subcarrier (where black level ends up), seen through the decoder's filter
    const double fc = 3.7e6, halfUs = 0.75, beta = kaiserBeta(40);
    const int side = (int)std::ceil((halfUs + 7 / 13.5) * rate * 1e-6) + 1;
    taps = 2 * side;
    std::vector<float> k((size_t)(phases + 1) * (size_t)taps);
    auto lp = [&](double us) { const double x = us / halfUs; if (std::fabs(x) >= 1) return 0.0; const double a = 2 * fc * us * 1e-6; return (std::fabs(a) < 1e-9 ? 1.0 : std::sin(kPi * a) / (kPi * a)) * kaiser(x, beta); };
    for (int p = 0; p <= phases; p++) {
        double sum = 0;
        std::vector<double> t((size_t)taps);
        for (int i = 0; i < taps; i++) {
            const double us = ((double)p / phases - (i - (side - 1))) / rate * 1e6;
            double v = 0;
            for (int q = -7; q <= 7; q++) v += kHelperDec[(size_t)std::abs(q)] * lp(us - q / 13.5);
            t[(size_t)i] = v; sum += v;
        }
        for (int i = 0; i < taps; i++) k[(size_t)p * taps + i] = (float)(t[(size_t)i] / sum);
    }
    return k;
}

} // namespace dect2
