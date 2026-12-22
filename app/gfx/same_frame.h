// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Is this frame the picture that is on the screen already? Then the GPU need not draw it again (main.cpp skips the render and the swap).
// The interface is built several times a second even when nothing moves; with no receiver running nearly every one of those frames is the
// same. Compared: the size, the clear colour, every draw list (vertices, indices, commands) and a count of texture uploads (the waterfall,
// video, maps change a texture while the vertices stay). Tests: tests/app/test_same_frame.cpp.
#pragma once
#include "imgui.h"
#include <cstdint>
#include <cstring>

namespace gfx {

// 64 bits at a time, two lanes: about 0.1 ms for a megabyte of vertices
inline uint64_t hashBytes(const void* data, size_t n, uint64_t seed) {
    const unsigned char* p = (const unsigned char*)data;
    const uint64_t k0 = 0x9E3779B97F4A7C15ull, k1 = 0xC2B2AE3D27D4EB4Full;
    auto rot = [](uint64_t v, int r) { return (v << r) | (v >> (64 - r)); };
    uint64_t a = seed ^ k0, b = seed + (uint64_t)n * k1;
    for (; n >= 16; n -= 16, p += 16) {
        uint64_t x, y;
        std::memcpy(&x, p, 8); std::memcpy(&y, p + 8, 8);
        a = rot(a ^ (x * k1), 31) * k0;
        b = rot(b ^ (y * k0), 29) * k1;
    }
    unsigned char tail[16] = {};
    if (n) std::memcpy(tail, p, n);   // (an empty list has no address)
    uint64_t x, y;
    std::memcpy(&x, tail, 8); std::memcpy(&y, tail + 8, 8);
    a = rot(a ^ (x * k1), 31) * k0;
    b = rot(b ^ (y * k0), 29) * k1;
    a ^= rot(b, 17);
    a ^= a >> 33; a *= k1; a ^= a >> 29;
    return a;
}

class SameFrame {
public:
    static constexpr double kRefreshS = 1.0;   // drawn at least this often, whatever the comparison says: a window system that lost the picture

    // true: the same as the last frame that was drawn. `uploads` counts texture changes. A frame with uploads since the last one is not
    // compared at all, so a running waterfall pays nothing for this.
    bool unchanged(const ImDrawData* dd, int fbW, int fbH, const float clear[4], uint32_t uploads, double now) {
        const bool moved = uploads != uploads_;
        uploads_ = uploads;
        uint64_t h = 0;
        if (moved || !dd || !dd->Valid || !hash(dd, fbW, fbH, clear, h)) { known_ = false; drawnAt_ = now; return false; }
        if (known_ && h == hash_ && now - drawnAt_ < kRefreshS && now >= drawnAt_) return true;
        known_ = true; hash_ = h; drawnAt_ = now;
        return false;
    }

private:
    static bool hash(const ImDrawData* dd, int fbW, int fbH, const float clear[4], uint64_t& out) {
        if (dd->Textures) for (const ImTextureData* t : *dd->Textures) if (t->Status != ImTextureStatus_OK) return false;   // the font atlas grew
        uint64_t h = hashBytes(clear, 4 * sizeof(float), ((uint64_t)(uint32_t)fbW << 32) | (uint32_t)fbH);
        for (const ImDrawList* l : dd->CmdLists) {
            for (const ImDrawCmd& c : l->CmdBuffer) {
                if (c.UserCallback) return false;   // it can draw anything
                const uint64_t f[4] = {(uint64_t)c.GetTexID(), ((uint64_t)c.VtxOffset << 32) | c.IdxOffset, c.ElemCount, 0};
                h = hashBytes(&c.ClipRect, sizeof c.ClipRect, h);
                h = hashBytes(f, sizeof f, h);
            }
            h = hashBytes(l->VtxBuffer.Data, (size_t)l->VtxBuffer.size_in_bytes(), h);
            h = hashBytes(l->IdxBuffer.Data, (size_t)l->IdxBuffer.size_in_bytes(), h);
        }
        out = h;
        return true;
    }

    bool known_ = false;
    uint64_t hash_ = 0;
    uint32_t uploads_ = 0;
    double drawnAt_ = 0;
};

}   // namespace gfx
