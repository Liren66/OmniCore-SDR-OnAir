// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Encoder for HDZero picture blocks, for tests: a picture to cell values. It has its own copy of the tables, typed separately from the
// decoder's. The choice of widths is a simple greedy one; how real transmitters choose is not known.
#pragma once
#include "dect2/hdzero/hdzero_picture.h"

namespace dect2 {
namespace hdzero {

// shape.cells() values of 0..15, unit after unit, not scrambled. p must be shape.width() x shape.height().
std::vector<uint8_t> encodePicture(const PictureShape& shape, const PicturePlanes& p);
// Encodes again only the blocks that the pixels left ... right, top ... bottom touch, into the cells of an earlier encodePicture().
void encodeArea(const PictureShape& shape, const PicturePlanes& p, int left, int top, int right, int bottom, std::vector<uint8_t>& cells);
// A picture with gradients, hard edges, fine noise texture and colour.
PicturePlanes testPicture(int width, int height, uint32_t seed);

} // namespace hdzero
} // namespace dect2
