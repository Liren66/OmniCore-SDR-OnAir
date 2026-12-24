// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISM sensors, the Emax W6 family (core/src/ism/ism_dec_emax.cpp, #981).
//
//   1. a real station: the pulses the reporter of #981 copied out of the pulse analyser, three messages of which the middle one is damaged
//   2. the other members of the family from frames quoted in rtl_433's notes and from frames made here
//   3. a damaged frame is not reported
#include "dect2/ism/ism_proto.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static const float kPulses[][2] = {   // pulse, gap (microseconds)
    {1260, 1303}, {90, 86}, {88, 90}, {90, 86}, {90, 88}, {88, 88}, {88, 88}, {90, 84}, {92, 86}, {88, 88}, {90, 86}, {90, 86}, {90, 86}, {90, 88}, {88, 88}, {92, 84},
    {92, 88}, {84, 92}, {86, 88}, {90, 88}, {90, 84}, {169, 158}, {90, 88}, {84, 92}, {176, 176}, {88, 88}, {92, 172}, {64, 82}, {90, 86}, {92, 176}, {90, 86}, {90, 88},
    {90, 88}, {88, 531}, {90, 262}, {354, 178}, {178, 146}, {90, 174}, {178, 442}, {90, 86}, {178, 88}, {88, 352}, {90, 90}, {92, 174}, {176, 793}, {92, 88}, {64, 174}, {262, 622},
    {90, 531}, {90, 795}, {178, 90}, {144, 264}, {90, 619}, {90, 352}, {66, 437}, {92, 172}, {90, 86}, {94, 441}, {90, 621}, {90, 86}, {90, 441}, {178, 534}, {266, 351}, {92, 621},
    {90, 176}, {88, 264}, {88, 592}, {90, 264}, {88, 266}, {90, 176}, {75, 336}, {90, 178}, {180, 262}, {90, 88}, {88, 442}, {88, 88}, {90, 88}, {92, 264}, {88, 90}, {176, 351},
    {90, 90}, {266, 86}, {270, 90}, {88, 441}, {180, 352}, {266, 88}, {88, 88}, {88, 1423}, {1781, 1275}, {92, 88}, {88, 88}, {88, 88}, {90, 86}, {90, 86}, {90, 86}, {90, 90},
    {88, 84}, {90, 88}, {92, 84}, {90, 88}, {88, 86}, {90, 92}, {86, 88}, {86, 88}, {88, 88}, {92, 86}, {88, 88}, {90, 86}, {90, 84}, {182, 176}, {88, 86}, {90, 86},
    {180, 178}, {88, 84}, {90, 174}, {88, 88}, {90, 88}, {90, 174}, {92, 56}, {88, 86}, {92, 84}, {90, 501}, {92, 264}, {352, 178}, {174, 178}, {88, 174}, {180, 441}, {94, 84},
    {178, 88}, {90, 349}, {64, 88}, {88, 180}, {176, 795}, {90, 88}, {90, 176}, {236, 617}, {92, 529}, {90, 795}, {180, 86}, {178, 262}, {90, 619}, {90, 354}, {90, 444}, {86, 178},
    {88, 88}, {90, 442}, {90, 559}, {92, 86}, {92, 442}, {178, 529}, {268, 352}, {90, 592}, {88, 176}, {92, 257}, {68, 591}, {90, 264}, {88, 266}, {90, 176}, {90, 324}, {88, 178},
    {178, 264}, {90, 90}, {88, 441}, {88, 90}, {86, 90}, {90, 264}, {90, 88}, {178, 354}, {90, 88}, {268, 88}, {270, 86}, {90, 439}, {182, 352}, {266, 88}, {88, 88}, {90, 1421},
    {1783, 1305}, {88, 86}, {92, 86}, {90, 86}, {90, 86}, {90, 88}, {88, 86}, {90, 86}, {90, 88}, {90, 86}, {92, 84}, {90, 88}, {92, 84}, {90, 88}, {90, 86}, {90, 86},
    {88, 88}, {88, 88}, {92, 84}, {90, 86}, {88, 90}, {178, 176}, {88, 88}, {90, 88}, {176, 176}, {88, 90}, {88, 174}, {92, 84}, {92, 86}, {90, 172}, {92, 88}, {88, 86},
    {88, 88}, {92, 527}, {92, 262}, {358, 176}, {178, 176}, {90, 174}, {176, 444}, {90, 84}, {180, 90}, {88, 322}, {90, 90}, {88, 176}, {180, 791}, {92, 96}, {52, 180}, {264, 619},
    {90, 531}, {88, 797}, {180, 90}, {176, 264}, {62, 619}, {90, 326}, {88, 442}, {88, 176}, {62, 86}, {92, 450}, {81, 591}, {86, 92}, {86, 442}, {180, 531}, {264, 354}, {92, 617},
    {92, 171}, {64, 266}, {88, 591}, {88, 266}, {90, 264}, {90, 176}, {90, 351}, {90, 178}, {178, 262}, {92, 86}, {88, 411}, {94, 86}, {90, 86}, {90, 264}, {90, 88}, {150, 354},
    {88, 88}, {270, 88}, {266, 88}, {90, 441}, {178, 354}, {262, 90}, {90, 84}, {92, 9077}, {19, 10729},
};

static IsmTrain frame(std::vector<uint8_t> b, int flip = -1) {
    std::vector<uint8_t> all = {0xff, 0xff, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xca, 0xca, 0x54};
    all.insert(all.end(), b.begin(), b.end());
    std::vector<int> bits;
    for (uint8_t v : all) for (int i = 7; i >= 0; i--) bits.push_back(v >> i & 1);
    if (flip >= 0) bits[80 + (size_t)flip] ^= 1;
    IsmTrain t; t.fsk = true;
    for (size_t i = 0; i < bits.size();) {
        size_t a = i;
        while (i < bits.size() && bits[i]) i++;
        const float p = (float)(i - a) * 88.f;
        a = i;
        while (i < bits.size() && !bits[i]) i++;
        t.p.push_back({p, (float)(i - a) * 88.f + (i >= bits.size() ? 9500.f : 0.f)});
    }
    return t;
}
static std::vector<uint8_t> summed(std::vector<uint8_t> b, int minus = 0) {
    b.resize(34, 0xaa);
    int s = 0;
    for (int i = 0; i < 31; i++) s += b[(size_t)i];
    b[31] = (uint8_t)(s - minus);
    return b;
}
static double value(const IsmReading& r, const char* name) {
    for (const auto& f : r.fields) if (f.name == name) return f.value;
    return -999;
}
static bool isAbout(double a, double b) { return std::fabs(a - b) < 0.06; }

int main() {
    {   // ---- 1. off the air
        IsmTrain t; t.fsk = true;
        for (const auto& p : kPulses) t.p.push_back({p[0], p[1]});
        const std::vector<IsmReading> rs = ismDecode(t);
        CHECK(rs.size() == 1, "#981: %zu readings", rs.size());
        if (!rs.empty()) {
            const IsmReading& r = rs[0];
            CHECK(r.model == "Emax-W6" && r.id == "799" && r.channel == 4 && r.battery == 1, "#981: %s id %s channel %d", r.model.c_str(), r.id.c_str(), r.channel);
            CHECK(isAbout(value(r, "Temperature"), 12.28) && value(r, "Humidity") == 76, "#981: %.2f C, %.0f %%", value(r, "Temperature"), value(r, "Humidity"));
            CHECK(isAbout(value(r, "Wind speed"), 15.4) && value(r, "Wind direction") == 259 && isAbout(value(r, "Rain"), 35.2), "#981: wind %.1f from %.0f, rain %.1f", value(r, "Wind speed"), value(r, "Wind direction"), value(r, "Rain"));
            CHECK(value(r, "UV index") == 0 && value(r, "Light") == 1828, "#981: UV %.0f, %.0f lux", value(r, "UV index"), value(r, "Light"));
        }
    }
    {   // ---- 2. rtl_433's examples (emax.c), and the scales in Celsius
        std::vector<IsmReading> rs = ismDecode(frame({0xAA, 0xA1, 0x6E, 0x95, 0xA6, 0xBA, 0xA5, 0x3B, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA,
                                                      0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xD4, 0xAA, 0x00}));
        CHECK(rs.size() == 1 && rs[0].model == "Altronics-X7064" && rs[0].id == "6e9" && rs[0].channel == 1 && value(rs[0], "Humidity") == 59 && isAbout(value(rs[0], "Temperature"), (0x6b5 - 900) * 0.1 / 1.8 - 32 / 1.8),
              "the X7064 example: %zu readings", rs.size());
        std::vector<uint8_t> st = {0xaa, 0x04, 0x59, 0x41, 0x06, 0x1f, 0x42, 0x01, 0x01, 0x01, 0x81, 0x01, 0x16, 0x01, 0x01, 0x01, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x9d, 0xad, 0x9e, 0};
        rs = ismDecode(frame(st));
        CHECK(rs.size() == 1 && rs[0].model == "Emax-W6" && value(rs[0], "Wind direction") == 128 && isAbout(value(rs[0], "Rain"), 4.2) && value(rs[0], "Humidity") == 66, "the station example: %zu readings", rs.size());
        st[29] = 0x16; st[14] = 0x91; st[15] = 0x03; st[16] = 30; st[4] = 2; st[5] = 0xc6;
        rs = ismDecode(frame(summed(st)));
        CHECK(rs.size() == 1 && rs[0].model == "LaCrosse-WS6262" && isAbout(value(rs[0], "Temperature"), 21.0) && isAbout(value(rs[0], "Wind gust"), 20) && value(rs[0], "Light") == 0x1002 * 10, "the WS6262: %zu readings", rs.size());
        st[14] = st[15] = 1;
        rs = ismDecode(frame(summed(st)));
        CHECK(rs.size() == 1 && rs[0].model == "Emax-EM3551H" && value(rs[0], "Light") == -999, "the EM3551H: %zu readings", rs.size());
        rs = ismDecode(frame(summed({0xaa, 0xa2, 0x12, 0x3b, 0xa2, 0xca, 0xa6, 40}, 0x9a)));
        CHECK(rs.size() == 1 && rs[0].model == "Altronics-X7064A" && rs[0].battery == 0 && isAbout(value(rs[0], "Temperature"), (0x2c6 - 500) * 0.1), "the X7064A: %zu readings", rs.size());
        // ---- 3. one wrong bit anywhere in the message: nothing, or not this device
        for (int k = 0; k < 256; k += 5) for (const IsmReading& r : ismDecode(frame(summed(st), k))) CHECK(r.model.rfind("Emax", 0) != 0 && r.model.rfind("Altronics", 0) != 0 && r.model.rfind("LaCrosse-WS6262", 0) != 0, "bit %d wrong and still read as %s", k, r.model.c_str());
    }
    printf("Emax W6: %s\n", fails ? "FAILED" : "all passed");
    return fails ? 1 : 0;
}
