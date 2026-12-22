// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// View > Performance overlay (perf_overlay.cpp)
#pragma once
struct App;

// every frame: the time the interface took to build, the redraw pace chosen; `wanted`: the overlay is on (else nothing is measured)
void perfSkipped();   // this frame was not drawn: the picture is on the screen already, or nobody can see it
void perfFrame(double now, double buildSec, double interval, bool battery, bool occluded, bool wanted);
void perfOverlayDraw(App& a);   // inside the ImGui frame, after the main window
