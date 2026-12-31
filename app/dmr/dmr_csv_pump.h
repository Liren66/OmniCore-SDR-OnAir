// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The continuous DMR call CSV (dmr_ui.cpp). Called once per frame in every mode, and once after the engine stops at exit.
#pragma once
struct App;
void dmrCsvPump(App& a);
