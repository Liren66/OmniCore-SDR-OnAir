// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdzero/hdzero_picture.h"
#include "dect2/dsp/simd.h"
#include "dect2/tv/player.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace hdzero {
namespace {

constexpr uint8_t kDoubt = 0x40, kLost = 0x80;   // flag bits of a stored cell
constexpr uint64_t kOnes = 0x0101010101010101ull;

// The tables of the block layout, as measured from real transmitters (HDZero has no published specification).
// Code -> width of the mean (L) and of the three level-1 magnitudes (w).
constexpr uint8_t kCode[64][2] = {
    {0,0},{1,1},{2,2},{3,3},{4,4},{5,5},{6,6},{1,0}, {2,0},{2,1},{3,0},{3,1},{3,2},{4,0},{4,1},{4,2},
    {4,3},{5,0},{5,1},{5,2},{5,3},{5,4},{6,0},{6,1}, {6,2},{6,3},{6,4},{6,5},{1,3},{2,4},{3,5},{4,6},
    {7,0},{7,1},{7,2},{7,3},{7,4},{7,5},{7,6},{7,7}, {8,0},{8,1},{8,2},{8,3},{8,4},{8,5},{8,6},{8,7},
    {8,8},{0,2},{0,3},{0,4},{1,4},{1,5},{1,6},{2,5}, {2,6},{3,6},{3,7},{4,7},{4,8},{5,7},{5,8},{6,8}};
// Luma coefficients 8..11: index -> widths of the first two and of the last two
constexpr uint8_t kPair[16][2] = {{0,0},{1,1},{2,2},{3,3},{0,3},{3,0},{1,3},{3,1},{0,4},{4,0},{1,4},{4,1},{2,4},{4,2},{2,0},{4,4}};
// Zigzag order, row * 8 + column; luma sends the first 32, colour the first 16
constexpr uint8_t kZigzag[32] = {
    000, 001, 010, 020, 011, 002, 003, 012, 021, 030, 040, 031, 022, 013, 004, 005,
    014, 023, 032, 041, 050, 060, 051, 042, 033, 024, 015, 006, 007, 016, 025, 034};

typedef float V4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));
typedef uint8_t B4 __attribute__((vector_size(4)));

struct Basis {
    V4 x[8][2];      // x[v]: the eight samples of column frequency v
    float y[7][4];   // y[u][n]: rows 0..3 of row frequency u (row 7 - n is the same with sign (-1)^u)
    Basis() {
        const double pi = 3.14159265358979323846;
        auto c = [&](int k, int n) { return (float)((k ? 0.5 : std::sqrt(0.125)) * std::cos(pi * (n + 0.5) * k / 8)); };
        for (int k = 0; k < 8; k++)
            for (int n = 0; n < 8; n++) x[k][n / 4][n % 4] = c(k, n);
        for (int k = 0; k < 7; k++)
            for (int n = 0; n < 4; n++) y[k][n] = c(k, n);
    }
};
const Basis kBasis;

// The bits of a block, bit 0 first, most significant first; everything past the end reads as 0.
struct Bits {
    uint64_t w[6];
    // n bits (0..63) from position pos
    DECT2_SIMD_MEMBER_BODY uint32_t get(unsigned pos, unsigned n) const {
        pos = pos < 256 ? pos : 256;
        const unsigned i = pos >> 6, s = pos & 63;
        const uint64_t v = (w[i] << s) | ((w[i + 1] >> 1) >> (63 - s));
        return (uint32_t)((v >> 1) >> (63 - n));
    }
};

// Eight bytes, each holding a sign or amplitude pair in bits 0 (I) and 1 (Q), as 16 bits: cell 0 first, I before Q.
DECT2_SIMD_BODY uint64_t gather(uint64_t w) {
    uint64_t x = __builtin_bswap64(((w & kOnes) << 1) | ((w >> 1) & kOnes));
    x = (x | (x >> 6)) & 0x000F000F000F000Full;
    x = (x | (x >> 12)) & 0x000000FF000000FFull;
    return (x | (x >> 24)) & 0xFFFF;
}

// puts len bits (1..64), right aligned in v, at position pos of the first 128
DECT2_SIMD_BODY void put(Bits& b, unsigned pos, unsigned len, uint64_t v) {
    const uint64_t top = v << (64 - len);
    if (pos >= 64) b.w[1] |= top >> (pos - 64);
    else {
        b.w[0] |= top >> pos;
        if (pos + len > 64) b.w[1] |= top << (64 - pos);
    }
}

// The bits of a block of c cells (c <= 23). Returns the flags of its cells, or'd together. bad: 1 for every amplitude bit not to be trusted.
DECT2_SIMD_BODY unsigned pack(const uint8_t* cell, int c, Bits& b, Bits& bad) {
    uint64_t sign = 0, amp = 0, doubt = 0, flags = 0;
    for (int k = 0; k < c; k += 8) {
        uint64_t w;
        std::memcpy(&w, cell + k, 8);   // little endian: byte 0 is the first cell; the store has 8 spare bytes at its end
        const int n = std::min(8, c - k);
        if (n < 8) w &= ~0ull >> (8 * (8 - n));
        flags |= w;
        sign = (sign << (2 * n)) | (gather(w) >> (16 - 2 * n));
        amp = (amp << (2 * n)) | (gather(w >> 2) >> (16 - 2 * n));
        doubt = (doubt << (2 * n)) | (gather(((w >> 6) & kOnes) * 3) >> (16 - 2 * n));
    }
    flags |= flags >> 32; flags |= flags >> 16; flags |= flags >> 8;
    std::memset(b.w, 0, sizeof b.w);
    put(b, 0, (unsigned)(2 * c), sign);
    put(b, (unsigned)(2 * c), (unsigned)(2 * c), amp);
    if (flags & kDoubt) {
        std::memset(bad.w, 0, sizeof bad.w);
        put(bad, (unsigned)(2 * c), (unsigned)(2 * c), doubt);
    }
    return (unsigned)flags & (kDoubt | kLost);
}

// Coefficients after the transform over the columns, one row of eight samples for each row frequency.
struct Acc {
    V4 t[7][2];
    float dc;      // coefficient 0
    bool detail;   // anything else is not zero
    template <int R> DECT2_SIMD_MEMBER_BODY void clear() {
        for (int u = 0; u < R; u++) t[u][0] = t[u][1] = V4{};
        dc = 0; detail = false;
    }
    DECT2_SIMD_MEMBER_BODY void add(int k, float v) {
        const int rc = kZigzag[k], u = rc >> 3, c = rc & 7;
        t[u][0] += kBasis.x[c][0] * v;
        t[u][1] += kBasis.x[c][1] * v;
        detail |= v != 0;
    }
};

// sign bit 1 = negative; magnitude 0 gives +p or -q
DECT2_SIMD_BODY float value(unsigned neg, unsigned m, int step, int p, int q) {
    const float mag = (float)(m ? (int)m * step : neg ? q : p);
    return neg ? -mag : mag;
}

// The head at bit pos: four signs, the mean (L bits) and coefficients 1..3 (w bits each). Returns the position after it.
template <bool D>
DECT2_SIMD_BODY unsigned head(const Bits& b, const Bits& bad, unsigned pos, unsigned code, int meanStep, int step, int p, int q, float scale, float prevDc, Acc& a) {
    const unsigned L = kCode[code][0], w = kCode[code][1], signPos = pos;
    const unsigned signs = b.get(pos, 4);
    pos += 4;
    const unsigned raw = b.get(pos, L), unsure = D ? bad.get(pos, L) : 0;
    const float neg = (signs & 8) ? -1.0f : 1.0f, unit = neg * (float)meanStep * scale;
    a.dc = (float)raw * unit;
    if (unsure) {   // the mean of the picture before, as far as the trusted bits allow it
        const float x = (float)(raw & ~unsure) * unit, y = (float)(raw | unsure) * unit;
        a.dc = std::max(std::min(x, y), std::min(prevDc, std::max(x, y)));
    }
    pos += L;
    a.add(0, a.dc);
    a.detail = false;
    for (int k = 1; k < 4; k++, pos += w) {
        if (D && bad.get(signPos + (unsigned)k, 1)) continue;
        a.add(k, value((signs >> (3 - k)) & 1, b.get(pos, w) & ~(D ? bad.get(pos, w) : 0u), step, p, q) * scale);
    }
    return pos;
}

// A later group: N signs, then N magnitudes, the first half wa bits wide and the second wb.
template <int N, bool D>
DECT2_SIMD_BODY unsigned group(const Bits& b, const Bits& bad, unsigned pos, int first, unsigned wa, unsigned wb, int step, int p, int q, float scale, Acc& a) {
    if (!(wa | wb)) return pos;
    const unsigned signPos = pos, signs = b.get(pos, N);
    pos += N;
    for (int i = 0; i < N; i++) {
        const unsigned w = i < N / 2 ? wa : wb;
        if (!(D && bad.get(signPos + (unsigned)i, 1)))
            a.add(first + i, value((signs >> (N - 1 - i)) & 1, b.get(pos, w) & ~(D ? bad.get(pos, w) : 0u), step, p, q) * scale);
        pos += w;
    }
    return pos;
}

template <bool D>
DECT2_SIMD_BODY void parseLuma(const Bits& b, const Bits& bad, float prevDc, Acc& a) {
    constexpr float scale = 128.0f / 24576.0f;
    const unsigned code = b.get(0, 6), w4 = b.get(6, 3), pair = b.get(9, 4), w12 = b.get(13, 3), w16 = b.get(16, 3), w24 = b.get(19, 2);
    a.clear<7>();
    unsigned pos = head<D>(b, bad, 21, code, 1024, 1024, 384, 512, scale, prevDc, a);
    pos = group<4, D>(b, bad, pos, 4, w4, w4, 2048, 768, 1024, scale, a);
    pos = group<4, D>(b, bad, pos, 8, kPair[pair][0], kPair[pair][1], pos > 64 ? 4096 : 2048, 768, 1024, scale, a);
    pos = group<4, D>(b, bad, pos, 12, w12, w12, pos > 64 ? 4096 : 2048, 768, 1024, scale, a);
    pos = group<8, D>(b, bad, pos, 16, w16, w16, pos > 64 ? 3072 : pos > 48 ? 1536 : 768, 0, 0, scale, a);
    group<8, D>(b, bad, pos, 24, w24, w24, 768, 0, 0, scale, a);
}

template <bool D>
DECT2_SIMD_BODY void parseChroma(const Bits& b, const Bits& bad, float prevDc, Acc& a) {
    constexpr float scale = 127.0f / 1920.0f;
    const unsigned code = b.get(0, 5), w4 = b.get(5, 3), w8 = b.get(8, 2);
    a.clear<5>();
    unsigned pos = 10;
    if (code) pos = head<D>(b, bad, pos, code, 256, 160, 60, 80, scale, prevDc, a);
    pos = group<4, D>(b, bad, pos, 4, w4, w4, 80, 20, 40, scale, a);
    group<8, D>(b, bad, pos, 8, w8, w8, 40, 0, 0, scale, a);   // the step of 8..15 is the least certain one
}

// x + 128, rounded and clipped to 0..255
DECT2_SIMD_BODY void storeRow(const V4 x[2], uint8_t* out) {
    const V4 lo = V4{} + 0.0f, hi = V4{} + 255.0f;
    for (int h = 0; h < 2; h++) {
        V4 v = x[h] + 128.5f;
        v = v > lo ? v : lo;
        v = v < hi ? v : hi;
        const B4 bytes = __builtin_convertvector(__builtin_convertvector(v, I4), B4);
        std::memcpy(out + 4 * h, &bytes, 4);
    }
}

// The transform over the rows (R row frequencies) and the block of pixels.
template <int R>
DECT2_SIMD_BODY void write(const Acc& a, uint8_t* out, int stride) {
    if (!a.detail) {
        const float v = std::min(255.0f, std::max(0.0f, a.dc * 0.125f + 128.5f));
        const uint64_t eight = kOnes * (uint64_t)(int)v;
        for (int n = 0; n < 8; n++) std::memcpy(out + n * stride, &eight, 8);
        return;
    }
    for (int n = 0; n < 4; n++) {
        V4 even[2], odd[2], top[2], bottom[2];
        for (int h = 0; h < 2; h++) {
            even[h] = a.t[0][h] * kBasis.y[0][n];
            odd[h] = a.t[1][h] * kBasis.y[1][n];
            for (int u = 2; u < R; u += 2) even[h] += a.t[u][h] * kBasis.y[u][n];
            for (int u = 3; u < R; u += 2) odd[h] += a.t[u][h] * kBasis.y[u][n];
            top[h] = even[h] + odd[h];
            bottom[h] = even[h] - odd[h];
        }
        storeRow(top, out + n * stride);
        storeRow(bottom, out + (7 - n) * stride);
    }
}

// (mean of the 8 x 8 pixels there now - 128) as a coefficient 0
DECT2_SIMD_BODY float meanThere(const uint8_t* p, int stride) {
    unsigned sum = 0;
    for (int n = 0; n < 8; n++)
        for (int k = 0; k < 8; k++) sum += p[n * stride + k];
    return ((float)sum / 64.0f - 128.0f) * 8.0f;
}

template <bool Luma>
DECT2_SIMD_BODY void block(const uint8_t* cell, int c, uint8_t* out, int stride, bool& kept, PictureStats& s) {
    Bits b, bad;
    const unsigned flags = pack(cell, c, b, bad);
    if (flags & kLost) { s.blocksKept++; kept = true; return; }
    Acc a;
    if (flags & kDoubt) {
        s.blocksDoubtful++;
        const float prev = meanThere(out, stride);
        if (Luma) parseLuma<true>(b, bad, prev, a); else parseChroma<true>(b, bad, prev, a);
    } else {
        if (Luma) parseLuma<false>(b, bad, 0, a); else parseChroma<false>(b, bad, 0, a);
    }
    write<Luma ? 7 : 5>(a, out, stride);
}

struct Job {
    const uint8_t* cells;
    uint8_t *y, *cb, *cr;
    PictureShape shape;
};

DECT2_SIMD_BODY PictureStats decodeRangeBody(const Job& j, size_t first, size_t end) {
    PictureStats s;
    const int cl = j.shape.lumaCells(), cc = j.shape.chromaCells(), w = j.shape.width();
    const size_t across = (size_t)j.shape.unitsAcross;
    for (size_t u = first; u < end; u++) {
        const uint8_t* cell = j.cells + u * (size_t)j.shape.cellsPerUnit;
        const size_t ux = u % across, at = (u / across) * 8 * (size_t)w;
        uint8_t* y = j.y + at + ux * 16;
        bool kept = false;
        block<true>(cell, cl, y, w, kept, s);
        block<true>(cell + cl, cl, y + 8, w, kept, s);
        block<false>(cell + 2 * cl, cc, j.cb + at / 2 + ux * 8, w / 2, kept, s);
        block<false>(cell + 2 * cl + cc, cc, j.cr + at / 2 + ux * 8, w / 2, kept, s);
        s.units++;
        s.unitsKept += kept;
    }
    return s;
}

DECT2_AVX2_DISPATCH(PictureStats, decodeRange, (const Job& j, size_t first, size_t end), (j, first, end))

} // namespace

void PicturePlanes::black(int w, int h) {
    width = w; height = h;
    y.assign((size_t)w * (size_t)h, 0);
    cb.assign((size_t)(w / 2) * (size_t)h, 128);
    cr = cb;
}

bool PictureDecoder::configure(const PictureShape& shape, PictureTrust trust) {
    trust_ = trust;
    if (!shape.valid()) {
        shape_ = {}; planes_ = {}; stats_ = {}; cells_.clear();
        return false;
    }
    const bool same = shape.unitsAcross == shape_.unitsAcross && shape.rows == shape_.rows && shape.cellsPerUnit == shape_.cellsPerUnit;
    shape_ = shape;
    if (!same) reset();
    return true;
}

void PictureDecoder::reset() {
    if (!shape_.valid()) return;
    planes_.black(shape_.width(), shape_.height());
    cells_.assign(shape_.cells() + 8, kLost);
    stats_ = {};
}

void PictureDecoder::feed(size_t first, size_t count, const uint8_t* values, const uint8_t* reliability) {
    const size_t total = shape_.cells();
    if (first >= total) return;
    count = std::min(count, total - first);
    uint8_t* out = cells_.data() + first;
    if (!reliability) {
        for (size_t i = 0; i < count; i++) out[i] = values[i] & 15;
        return;
    }
    const uint8_t lost = trust_.lost, amp = trust_.amplitude;
    for (size_t i = 0; i < count; i++)
        out[i] = (uint8_t)((values[i] & 15) | (reliability[i] < lost ? kLost : 0) | (reliability[i] < amp ? kDoubt : 0));
}

PictureStats PictureDecoder::decodeUnits(size_t first, size_t count) {
    const size_t units = shape_.units();
    if (first >= units) return {};
    const Job j{cells_.data(), planes_.y.data(), planes_.cb.data(), planes_.cr.data(), shape_};
    return decodeRange(j, first, first + std::min(count, units - first));
}

void PictureDecoder::endPicture(const PictureStats& sum) {
    stats_ = sum;
    std::fill(cells_.begin(), cells_.end(), kLost);
}

const PicturePlanes& PictureDecoder::finish() {
    endPicture(decodeUnits(0, shape_.units()));
    return planes_;
}

void toVideoFrame(const PicturePlanes& p, double dar, VideoFrame& f) {
    const int w = p.width, h = p.height;
    f.w = w; f.h = h; f.dar = dar;
    f.bt709 = false; f.fullRange = true; f.interlaced = false;
    f.rgba.clear();
    f.y = p.y;
    f.uv.resize((size_t)w * (size_t)(h / 2));
    const int cw = w / 2;
    for (int r = 0; r < h / 2; r++) {
        uint8_t* out = f.uv.data() + (size_t)r * (size_t)w;
        const size_t top = (size_t)(2 * r) * (size_t)cw;
        for (int x = 0; x < cw; x++) {
            out[2 * x] = (uint8_t)((p.cb[top + x] + p.cb[top + cw + x] + 1) >> 1);
            out[2 * x + 1] = (uint8_t)((p.cr[top + x] + p.cr[top + cw + x] + 1) >> 1);
        }
    }
}

} // namespace hdzero
} // namespace dect2
