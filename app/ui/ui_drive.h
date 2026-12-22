// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The click-through test (docs/UI-DRIVE.md): the real app, driven with its own mouse and keyboard input. On only when the
// environment variable DECT2_UIDRIVE names a scenario (tools/ui_drive.sh sets it up with a throw-away profile); otherwise
// every call below does nothing.
#pragma once

struct App;
struct GLFWwindow;
struct ImDrawData;

namespace uidrive {

bool wanted();                            // DECT2_UIDRIVE is set
bool active();                            // the script runs
bool drawThisFrame();                     // the script runs and this frame is drawn (every frame, or every n-th: DECT2_UIDRIVE_DRAW_EVERY=n)
void start(App& a);                       // after start-up: choose the interface, start the script
void input();                             // between the GLFW back end's NewFrame and ImGui::NewFrame: the script's mouse and keys
void frameEnd(App& a, GLFWwindow* w);     // after ImGui::Render and the screen reader tree: run the script to its next wait
void shrinkPicture(ImDrawData* dd);        // before the frame is drawn: most frames at a quarter of the width and height
void addWorkTime(double seconds);   // main thread: time the frame took to build its windows and to draw (logged per part of a scenario)
void tagMode(int modeIndex);              // right after a mode row or tile: the last item is the row of kModes[modeIndex]
int exitCode();                           // 0, or 5 when the script found something that does not work

}  // namespace uidrive
