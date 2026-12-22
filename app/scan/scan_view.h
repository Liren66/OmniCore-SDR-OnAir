// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Scan view: a tab bar (Sweep, Hunt, Memories, Survey, Channels, Radios, Lists, Log) shown in place of the receiver.
#pragma once
struct App;

bool& scanViewFlag();   // the Scan view is showing (never saved; DECT2_SCANVIEW=1 opens it)
void scanPanel(App& a);   // the body of the Scan view

enum class ScanTab { Sweep, Hunt, Memories, Survey, Channels, Radios, Lists, Log };
void scanViewOpen(ScanTab t);   // shows the Scan view with this tab in front
