// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Receive / Transmit / Ham / Scan switch: four words on one line, the current view on a lighter cell.
#pragma once

// Draws the words at the cursor and returns their width. totalW > 0 stretches them to that width (touch sheet); 0 = natural width.
// rowH: the height of the cells (0: one frame). transmitting: Transmit is red while a transmission runs.
float drawViewSwitch(bool transmitting, float totalW = 0.f, float rowH = 0.f);
