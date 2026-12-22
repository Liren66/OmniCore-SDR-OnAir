// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The radiosonde map's marks (sonde_map_overlay.h).
#include "dect2/sonde/sonde_map_overlay.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>


namespace dect2 {

std::vector<SondeMapMark> sondeMapMarks(const SondeMapBox& b, const KnownSondeSites* known, const std::vector<SondeSite>& learned,
                                        const SondeMapStation& st, size_t maxKnown) {
    auto inside = [&](double la, double lo) {
        if (la < b.south || la > b.north) return false;
        return b.west <= b.east ? (lo >= b.west && lo <= b.east) : (lo >= b.west || lo <= b.east);
    };
    std::vector<SondeMapMark> out;
    for (const SondeSite& s : learned) {
        if (!inside(s.lat, s.lon)) continue;
        SondeMapMark m; m.kind = SondeMapMark::LearnedSite; m.lat = s.lat; m.lon = s.lon; m.label = s.name; m.launches = s.launches;
        out.push_back(m);
    }
    if (known) {
        for (const SondeSiteRef* k : known->inBox(b.south, b.west, b.north, b.east, maxKnown)) {
            bool hidden = false;
            for (const SondeSite& s : learned) if (sondeSiteKm(k->lat, k->lon, s.lat, s.lon) < KnownSondeSites::kNameKm) { hidden = true; break; }
            if (hidden) continue;
            SondeMapMark m; m.kind = SondeMapMark::KnownSite; m.lat = k->lat; m.lon = k->lon; m.label = k->name;
            out.push_back(m);
        }
    }
    if (st.set && std::fabs(st.lat) <= 90 && std::fabs(st.lon) <= 180 && inside(st.lat, st.lon)) {
        SondeMapMark m; m.kind = st.live ? SondeMapMark::ChaseCar : SondeMapMark::Station; m.lat = st.lat; m.lon = st.lon;
        m.label = st.label.empty() ? std::string("My station") : st.label;
        out.push_back(m);
    }
    return out;
}

}  // namespace dect2
