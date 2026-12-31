// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HDZero picture blocks: from the cells of one picture to pixels.
//
// A picture is units of 16 x 8 pixels, row by row from the top. A unit is four 8 x 8 DCT blocks in this order: luma left, luma right, Cb, Cr
// (a colour block covers the whole unit, so colour is 4:2:2). Each block has its own run of cells and a fixed bit layout; there is no error
// correction. Blocks are independent of each other, so any range of units may be decoded on its own.
//
// Cells come in as 4-bit values after descrambling (bit 0 I sign, bit 1 Q sign, bit 2 I outer, bit 3 Q outer) with one reliability byte each.
// The first half of a block's bits are the sign bits of its cells, the second half the amplitude bits, which fail first. So:
//   reliability below PictureTrust::lost       the cell is not there: its block keeps the previous picture;
//   reliability below PictureTrust::amplitude  its two amplitude bits are not trusted: in a magnitude they read as 0 (the sign
//                                              stays), a coefficient whose sign is one of them is dropped, and a block mean is the previous
//                                              picture's mean as far as the trusted bits allow.
//
// Planes are 8-bit, full range, BT.601: R = Y + 1.402 (Cr - 128), G = Y - 0.344 (Cb - 128) - 0.714 (Cr - 128), B = Y + 1.772 (Cb - 128).
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
struct VideoFrame;   // dect2/tv/player.h
namespace hdzero {

struct PictureShape {
    int unitsAcross = 0, rows = 0, cellsPerUnit = 0;   // cellsPerUnit: 54, 56, 62 or 66
    bool valid() const { return unitsAcross > 0 && unitsAcross <= 256 && rows > 0 && rows <= 256 && lumaCells() > 0; }
    // cells of each of the two luma blocks and of each of the two colour blocks; 0 for an unknown unit size
    int lumaCells() const { return cellsPerUnit == 54 ? 19 : cellsPerUnit == 56 ? 20 : cellsPerUnit == 62 ? 22 : cellsPerUnit == 66 ? 23 : 0; }
    int chromaCells() const { return lumaCells() ? cellsPerUnit / 2 - lumaCells() : 0; }
    size_t units() const { return (size_t)unitsAcross * (size_t)rows; }
    size_t cells() const { return units() * (size_t)cellsPerUnit; }
    int width() const { return unitsAcross * 16; }
    int height() const { return rows * 8; }
};

struct PicturePlanes {
    int width = 0, height = 0;           // luma; cb and cr are width / 2 x height (4:2:2)
    std::vector<uint8_t> y, cb, cr;
    void black(int w, int h);
};

struct PictureStats {
    uint32_t units = 0;            // decoded
    uint32_t unitsKept = 0;        // units with one block or more left as in the previous picture
    uint32_t blocksKept = 0;       // blocks left as they were (a cell was lost)
    uint32_t blocksDoubtful = 0;   // blocks decoded without trusting some amplitude bits
    PictureStats& operator+=(const PictureStats& o) {
        units += o.units; unitsKept += o.unitsKept; blocksKept += o.blocksKept; blocksDoubtful += o.blocksDoubtful;
        return *this;
    }
};

struct PictureTrust { uint8_t lost = 32, amplitude = 96; };

class PictureDecoder {
public:
    // false (and nothing is decoded) for a shape that is not valid. A new shape starts from a black picture.
    bool configure(const PictureShape& shape, PictureTrust trust = {});
    void reset();   // retune: black picture, no cells
    // Cells [first, first + count) of the current picture, in any pieces and order; what is never fed counts as lost. Cells past the end of
    // the picture are ignored. reliability may be null: every cell is then sure.
    void feed(size_t first, size_t count, const uint8_t* values, const uint8_t* reliability);
    // Threads: decodeUnits for ranges that do not overlap may run at the same time (no feed during them), then one endPicture with the sum.
    PictureStats decodeUnits(size_t first, size_t count);
    void endPicture(const PictureStats& sum);   // forgets the cells: the next feed belongs to the next picture
    const PicturePlanes& finish();              // decodes every unit and ends the picture
    const PicturePlanes& picture() const { return planes_; }
    const PictureStats& stats() const { return stats_; }   // of the last picture ended
    const PictureShape& shape() const { return shape_; }

private:
    PictureShape shape_;
    PictureTrust trust_;
    PicturePlanes planes_;
    PictureStats stats_;
    std::vector<uint8_t> cells_;   // value, plus flag bits for lost and doubtful cells
};

// The planes as the picture the app draws: NV12 (colour rows averaged in pairs), bt709 false, fullRange true. dar: display aspect ratio of
// the picture (from the mode and the status packet), 0 = square pixels.
void toVideoFrame(const PicturePlanes& p, double dar, VideoFrame& f);

} // namespace hdzero
} // namespace dect2
