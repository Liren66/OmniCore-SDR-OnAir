// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The most frequent traffic events of the built-in table (core/src/fm/fm_tmc.cpp), marked for the language catalogues: the traffic list shows them
// in the interface language when the user has no event list of their own (#1104). Every other event stays in English.
#pragma once
#include "../i18n/i18n.h"
inline const char* const kTmcEventTexts[] = {
    N_("traffic problem"), N_("bridge closed"), N_("tunnel closed"), N_("overtaking lane closed"), N_("stationary traffic"), N_("queuing traffic"),
    N_("slow traffic"), N_("heavy traffic"), N_("traffic congestion cleared"), N_("danger of stationary traffic"), N_("danger of queuing traffic"),
    N_("accident"), N_("serious accident"), N_("multi-vehicle accident"), N_("broken down vehicle"), N_("broken down heavy lorr(y/ies)"),
    N_("vehicle fire"), N_("road closed due to accident"), N_("accident cleared"), N_("closed"), N_("blocked"), N_("entry slip road closed"),
    N_("exit slip road closed"), N_("slip roads closed"), N_("reopened"), N_("lane closed"), N_("right lane closed"), N_("left lane closed"),
    N_("centre lane closed"), N_("hard shoulder closed"), N_("two lanes closed"), N_("contraflow"), N_("narrow lanes"),
    N_("carriageway reduced to one lane"), N_("carriageway closed"), N_("both directions closed"), N_("roadworks"), N_("major roadworks"),
    N_("maintenance work"), N_("resurfacing work"), N_("closed due to roadworks"), N_("roadworks cleared"), N_("long-term roadworks"),
    N_("slow moving maintenance vehicles"), N_("flooding"), N_("rockfalls"), N_("animals on roadway"), N_("slippery road"), N_("ice"),
    N_("danger of ice"), N_("snow on the road"), N_("heavy snowfall"), N_("snowfall"), N_("heavy rain"), N_("rain"), N_("strong winds"),
    N_("dense fog"), N_("fog"), N_("visibility reduced"), N_("demonstration"), N_("police checkpoint"), N_("delays"), N_("long delays"),
    N_("delays expected"), N_("car park full"),
};
