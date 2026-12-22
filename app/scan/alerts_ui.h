// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Scan alerts: the rule editor (Learn tab) and the hook that runs the rules on each proven hit of the Hunt. The rules are kept in the
// preference "scanAlerts" (core/include/dect2/scan/alerts.h). With no rule added nothing is sent.
#pragma once
#include <string>

struct App;

void alertsSection(App& a);      // the rule list and editor
void scanAlertsWindow(App& a);   // Alerts > Scan hits (a.scanAlertsOpen), every frame
void alertsOnProvenHit(App& a, double freqHz, const std::string& mode, bool newFrequency);      // Hunt: a proven hit was parked on
