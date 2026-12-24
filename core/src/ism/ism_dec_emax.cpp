// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISM sensors, the 5.6 addition (#981): the Emax W6 weather stations and their rebrands (Altronics X7063 / X7064, Optex 990040, Infactory
// FWS-1200, Newentor Q9, Otio 810025, Orium 13093, TechniSat IMETEO X6, LaCrosse WS6262, ...), 433 / 868 / 915 MHz.
//
// The format is the one of rtl_433's emax.c (Christian W. Zuckschwerdt, Profboc75, after Thomas White). FSK, about 88 us a bit; preamble and
// sync aa aa ca ca 54, then 32 bytes, the last one the sum of the 31 before it; the message is sent three times in one burst.
//   byte 1  sensor kind (0: the wind and rain station), channel      byte 2, 3 high: id
//   byte 3  bit 3: battery low, bit 2: pairing button, bits 1, 0: which temperature scale
// In the station's messages the values from byte 7 on are sent one higher than they are, so that no byte is 0.
#include "ism_internal.h"

namespace dect2 {
namespace ism_detail {

void decEmax(Bits& B, Out& out) {
    static const uint8_t pre[5] = {0xaa, 0xaa, 0xca, 0xca, 0x54};
    for (int row = 0; row < B.rows(); row++)
        for (unsigned pos = 0; (pos = B.search(row, pos, pre, 40)) + 40 + 256 <= B.n[row]; pos++) {
            uint8_t b[32];
            B.extract(row, pos + 40, b, 256);
            const int kind = b[1] >> 4, scale = b[3] & 3;
            int sum = addBytes(b, 31);
            if (kind && scale == 3) sum -= 0x9a;
            if ((uint8_t)sum != b[31]) continue;
            const char* model = nullptr;
            bool gust = false, sun = false, celsius = false;
            if (kind) {
                if (scale != 1 && scale != 3) continue;
                model = scale == 1 ? "Altronics-X7064" : "Altronics-X7064A";
                celsius = scale == 3;
            } else if (b[29] == 0x17) {
                sun = ((uint8_t)(b[13] - 1) & 0xc0) != 0xc0;      // the IMETEO X6 has no light sensor and says so in these bits
                model = sun ? "Emax-W6" : "IMETEO-X6";
            } else if (b[29] == 0x16) {
                gust = true;
                sun = celsius = !(b[14] == 1 && b[15] == 1);
                model = sun ? "LaCrosse-WS6262" : "Emax-EM3551H";
            } else continue;
            IsmReading R = mk(model, "Weather", hexs((unsigned)(b[2] << 4 | b[3] >> 4), 3), "CHECKSUM");
            R.channel = b[1] & 15;
            R.battery = b[3] & 8 ? 0 : 1;
            const int t = kind ? (b[4] & 15) << 8 | (b[5] & 0xf0) | (b[6] & 15) : (b[4] & 15) << 8 | b[5];
            R.add("Temperature", celsius ? (t - 500) * 0.1 : ((t - 900) * 0.1 - 32) / 1.8, "C", 1);
            R.add("Humidity", kind ? b[7] : b[6], "%", 0);
            if (!kind) {
                auto v = [&](int i) { return (int)(uint8_t)(b[i] - 1); };
                R.add("Wind speed", (v(7) << 8 | v(8)) * 0.2, "km/h", 1);
                if (gust) R.add("Wind gust", b[16] / 1.5, "km/h", 1);
                R.add("Wind direction", (v(9) & 15) << 8 | v(10), "deg", 0);
                R.add("Rain", (v(11) << 8 | v(12)) * 0.2, "mm", 1);
                if (sun) {
                    R.add("UV index", v(13) & 0x1f, "", 0);
                    R.add("Light", ((v(14) & 0x7f) << 8 | v(15)) * (v(14) & 0x80 ? 10 : 1), "lux", 0);
                }
            }
            if (b[3] & 4) R.add("Pairing", 1, "", 0);
            out.push_back(R);
            return;
        }
}

} // namespace ism_detail
} // namespace dect2
