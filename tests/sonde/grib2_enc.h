// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test-only GRIB2 writer: one message, one field (UGRD at 500 hPa on a 1 degree grid from 50 N, 10 E, scanning +i +j), sections 0 to 8,
// data template 5.0, 5.2 or 5.3 (order 1 or 2), or any template number with a bare 5.0 body (to test the refusal). Values go in with a
// decimal scale of 2 (D = 2), so 1000 + 3.5 i - 2.25 j round-trips exactly.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace grib2enc {

struct W {   // big-endian bit writer
    std::vector<uint8_t> b; int fill = 0;   // bits used in the last byte (0: none open)
    void put(uint64_t v, int n) {
        for (int i = n - 1; i >= 0; i--) {
            if (fill == 0) b.push_back(0);
            b.back() |= (uint8_t)(((v >> i) & 1u) << (7 - fill));
            fill = (fill + 1) & 7;
        }
    }
    void align() { fill = 0; }
};
inline void be(std::vector<uint8_t>& o, uint64_t v, int n) { for (int i = n - 1; i >= 0; i--) o.push_back((uint8_t)(v >> (8 * i))); }
inline void sm(std::vector<uint8_t>& o, int64_t v, int n) { const uint64_t m = (uint64_t)(v < 0 ? -v : v); be(o, m | (v < 0 ? (1ull << (8 * n - 1)) : 0), n); }
inline int bitsFor(uint64_t x) { int n = 0; while (x) { n++; x >>= 1; } return n; }
inline std::vector<uint8_t> section(int num, const std::vector<uint8_t>& body) {
    std::vector<uint8_t> s; be(s, body.size() + 5, 4); s.push_back((uint8_t)num); s.insert(s.end(), body.begin(), body.end()); return s;
}

// What the default message leaves plain, to cover more of the decoder: E (binary scale, 0 or negative), a group-width reference, group lengths
// from lenRef + stored * increment, the latitude of the first point (negative: sign bit) and the scanning mode byte (0x40: +i +j; 0xC0: -i +j;
// 0x00: +i -j).
struct Opt { int E = 0; bool widthRef = false; bool varLen = false; double lat1 = 50; int scan = 0x40; double lon1 = 10; };

// tmpl 0, 2, 3 are real; any other number writes a 5.0 body under that template number. order 1 or 2 for tmpl 3.
inline std::vector<uint8_t> encode(const std::vector<double>& v, int nx, int ny, int tmpl, int order = 1, const Opt& o = Opt()) {
    const size_t n = v.size();
    std::vector<int64_t> s(n);
    for (size_t i = 0; i < n; i++) s[i] = std::llround(v[i] * 100.0);
    std::vector<uint8_t> d7, d5;   // section 7 body, section 5 body (after the point count)
    float R = 0; int bits = 0;
    int ng = 0, widthBits = 0, lenBits = 1, extra = 4, widthRef = 0, lenInc = 1; uint32_t lastLen = 0, lenRef = 4;
    const int64_t mul = int64_t(1) << (o.E < 0 ? -o.E : 0);   // E = -k: stored values are 2^k times the scaled ones
    if (tmpl != 2 && tmpl != 3) {   // simple packing
        const int64_t mn = *std::min_element(s.begin(), s.end());
        R = (float)mn;   // value = R + X * 2^E
        int64_t mx = 0; for (auto x : s) mx = std::max(mx, (x - mn) * mul);
        bits = bitsFor((uint64_t)mx);
        W w; for (auto x : s) w.put((uint64_t)((x - mn) * mul), bits);
        d7 = w.b;
    } else {
        for (auto& x : s) x *= mul;
        std::vector<int64_t> X(n); int64_t minimum = 0, f1 = 0, f2 = 0;
        if (tmpl == 2) X = s;
        else {
            f1 = s[0]; f2 = s[1];
            std::vector<int64_t> dd(n, 0);
            for (size_t i = (size_t)order; i < n; i++) dd[i] = order == 1 ? s[i] - s[i - 1] : s[i] - 2 * s[i - 1] + s[i - 2];
            minimum = dd[(size_t)order]; for (size_t i = (size_t)order; i < n; i++) minimum = std::min(minimum, dd[i]);
            for (size_t i = (size_t)order; i < n; i++) X[i] = dd[i] - minimum;
            for (int i = 0; i < order; i++) X[(size_t)i] = 0;
        }
        // groups of 4, or cycling 3, 5, 7 (lenRef 3, increment 2, stored 0, 1, 2); the last one takes what is left
        std::vector<size_t> start, glens;
        { const size_t cyc[3] = {3, 5, 7}; size_t c = 0;
          for (size_t k = 0; k < n; c++) { const size_t L = std::min(n - k, o.varLen ? cyc[c % 3] : (size_t)4); start.push_back(k); glens.push_back(L); k += L; } }
        ng = (int)start.size();
        lastLen = (uint32_t)glens.back();
        if (o.varLen) { lenRef = 3; lenInc = 2; lenBits = 2; }
        std::vector<uint64_t> ref(ng), wd(ng);
        for (int g = 0; g < ng; g++) {
            const size_t a = start[g], z = a + glens[g];
            int64_t mn = X[a], mx = X[a]; for (size_t i = a; i < z; i++) { mn = std::min(mn, X[i]); mx = std::max(mx, X[i]); }
            ref[g] = (uint64_t)mn; wd[g] = (uint64_t)bitsFor((uint64_t)(mx - mn));
        }
        uint64_t maxRef = 0, maxW = 0; for (int g = 0; g < ng; g++) { maxRef = std::max(maxRef, ref[g]); maxW = std::max(maxW, wd[g]); }
        if (o.widthRef) { widthRef = (int)*std::min_element(wd.begin(), wd.end()); for (auto& x : wd) x -= (uint64_t)widthRef; maxW = 0; for (auto x : wd) maxW = std::max(maxW, x); }
        bits = bitsFor(maxRef); widthBits = bitsFor(maxW);
        W w;
        if (tmpl == 3) { for (int i = 0; i < order; i++) sm(w.b, i == 0 ? f1 : f2, extra); sm(w.b, minimum, extra); }
        for (int g = 0; g < ng; g++) w.put(ref[g], bits);
        w.align();
        for (int g = 0; g < ng; g++) w.put(wd[g], widthBits);
        w.align();
        for (int g = 0; g < ng; g++) w.put(o.varLen ? (glens[g] - 3) / 2 : 0, lenBits);   // stored length: (len - lenRef) / increment; the last is the true length
        w.align();
        for (int g = 0; g < ng; g++) {
            const size_t a = start[g], z = a + glens[g];
            for (size_t i = a; i < z; i++) w.put((uint64_t)(X[i] - (int64_t)ref[g]), (int)(wd[g] + (uint64_t)widthRef));
        }
        d7 = w.b;
    }
    // section 5 body
    be(d5, n, 4);
    be(d5, (uint64_t)tmpl, 2);
    { uint32_t u; std::memcpy(&u, &R, 4); be(d5, u, 4); }
    sm(d5, o.E, 2); sm(d5, 2, 2);   // E, D = 2
    d5.push_back((uint8_t)bits); d5.push_back(0);   // bits per value, type of original values
    if (tmpl == 2 || tmpl == 3) {
        d5.push_back(1);              // group splitting: general
        d5.push_back(0);              // no missing values
        be(d5, 0, 4); be(d5, 0, 4);   // missing substitutes
        be(d5, (uint64_t)ng, 4);
        d5.push_back((uint8_t)widthRef);   // reference of the group widths
        d5.push_back((uint8_t)widthBits);
        be(d5, lenRef, 4);
        d5.push_back((uint8_t)lenInc);     // length increment
        be(d5, lastLen, 4);
        d5.push_back((uint8_t)lenBits);
        if (tmpl == 3) { d5.push_back((uint8_t)order); d5.push_back((uint8_t)extra); }
    }
    std::vector<uint8_t> m;
    // section 1: reference time 2026-12-21 00:00:00, significance 1, production status 0, data type 1
    std::vector<uint8_t> s1; be(s1, 7, 2); be(s1, 0, 2); s1.push_back(2); s1.push_back(1); s1.push_back(1); be(s1, 2026, 2);
    s1.push_back(12); s1.push_back(21); s1.push_back(0); s1.push_back(0); s1.push_back(0); s1.push_back(0); s1.push_back(1);
    std::vector<uint8_t> s3; s3.push_back(0); be(s3, (uint64_t)n, 4); s3.push_back(0); s3.push_back(0); be(s3, 0, 2);   // template 3.0
    s3.push_back(6); s3.push_back(0); be(s3, 0, 4); s3.push_back(0); be(s3, 0, 4); s3.push_back(0); be(s3, 0, 4);       // earth shape and radii
    be(s3, (uint64_t)nx, 4); be(s3, (uint64_t)ny, 4); be(s3, 0, 4); be(s3, 0xffffffffu, 4);
    const int64_t la1 = std::llround(o.lat1 * 1e6);
    const int64_t lo1 = std::llround(o.lon1 * 1e6);
    sm(s3, la1, 4); be(s3, (uint64_t)lo1, 4); s3.push_back(0x30);
    sm(s3, la1 + (int64_t)(ny - 1) * 1000000, 4); be(s3, (uint64_t)(lo1 + (int64_t)(nx - 1) * 1000000), 4);
    be(s3, 1000000, 4); be(s3, 1000000, 4); s3.push_back((uint8_t)o.scan);
    std::vector<uint8_t> s4; be(s4, 0, 2); be(s4, 0, 2);   // no coordinate values, template 4.0
    s4.push_back(2); s4.push_back(2); s4.push_back(2); s4.push_back(0); s4.push_back(0); be(s4, 0, 2); s4.push_back(0);   // UGRD, process, background, analysis, cutoffs
    s4.push_back(1); be(s4, 6, 4); s4.push_back(100); s4.push_back(0); be(s4, 50000, 4); s4.push_back(255); s4.push_back(0); be(s4, 0, 4);   // +6 h, 500 hPa
    std::vector<uint8_t> s6 = {255};
    m.insert(m.end(), {'G', 'R', 'I', 'B', 0, 0, 0, 2});
    std::vector<uint8_t> body;
    auto add = [&](const std::vector<uint8_t>& x) { body.insert(body.end(), x.begin(), x.end()); };
    add(section(1, s1)); add(section(3, s3)); add(section(4, s4)); add(section(5, d5)); add(section(6, s6)); add(section(7, d7));
    be(m, body.size() + 16 + 4, 8);
    m.insert(m.end(), body.begin(), body.end());
    m.insert(m.end(), {'7', '7', '7', '7'});
    return m;
}

}  // namespace grib2enc
