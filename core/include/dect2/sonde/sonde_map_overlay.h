// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the radiosonde map draws besides the sondes (4.0): every launch site in view with its name (the known list of sonde_sites_known.h,
// the sites learned from the sondes heard, sonde_sites.h) and the user's own station with its callsign (or the chase car, from a live
// GPS). Pure data, so the tests can check it.
#pragma once
#include "dect2/sonde/sonde_sites.h"
#include "dect2/sonde/sonde_sites_known.h"
#include "dect2/sonde/sonde_tel.h"
#include <string>
#include <vector>

namespace dect2 {

struct SondeMapBox { double south = -90, west = -180, north = 90, east = 180; };   // west > east: the view crosses the 180 degree line
struct SondeMapStation { bool set = false, live = false; double lat = 0, lon = 0; std::string label; };   // live: a GPS fix now (chase car)

struct SondeMapMark {
    enum Kind { KnownSite, LearnedSite, Station, ChaseCar };
    Kind kind = KnownSite;
    double lat = 0, lon = 0;
    std::string label;
    int launches = 0;          // learned sites: launches heard
};

// The marks inside the box. A learned site hides a known site within 15 km (it carries that site's name already); known sites are
// thinned to maxKnown when the view is zoomed far out. The station is labelled with its callsign ("My station" without one).
std::vector<SondeMapMark> sondeMapMarks(const SondeMapBox& box, const KnownSondeSites* known, const std::vector<SondeSite>& learned,
                                        const SondeMapStation& station, size_t maxKnown = 400);

}  // namespace dect2
