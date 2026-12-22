// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DMR Tier III fleet numbers (#949): the dialled "prefix-fleet-number" form some radio programming software shows ("328-20-223") for a
// 24-bit air-interface address. The informative user dialling plan of ETSI TS 102 361-4 Annex E (E.3.1.3.3 individual, E.3.1.4.3 group):
//   individual, fleet 20 - 41: AI  = (NP - 328) * 0x8000 + (FIN - 20) * 700 + (IN - 200) + 0x100001   (IN 200 - 899)
//   individual, fleet 42 - 89: AI  = (NP - 328) * 0x8000 + (FIN - 42) * 350 + (IN - 200) + 0x103C29   (IN 200 - 549)
//   group,      fleet 20 - 89: GID = (NP - 328) * 0x8000 + (FGN - 20) * 100 + (GN - 900) + 0x100001   (GN 900 - 999)
// Header only. "" for an address outside the plan (below 0x100001, or in a gap of the 32768 addresses of a prefix).
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>

namespace dect2 {

inline std::string dmrFleetText(uint32_t id, bool group) {
    if (id < 0x100001u || id > 0xFFFFFFu) return "";
    const uint32_t v = id - 0x100001u, np = 328 + v / 0x8000u, r = v % 0x8000u;
    unsigned fleet = 0, num = 0;
    if (group) {
        if (r >= 70 * 100) return "";
        fleet = 20 + r / 100; num = 900 + r % 100;
    } else if (r < 22 * 700) {
        fleet = 20 + r / 700; num = 200 + r % 700;
    } else if (r - 22 * 700 < 48 * 350) {
        fleet = 42 + (r - 22 * 700) / 350; num = 200 + (r - 22 * 700) % 350;
    } else return "";
    char b[24];
    snprintf(b, sizeof b, "%u-%02u-%03u", np, fleet, num);
    return b;
}

}  // namespace dect2
