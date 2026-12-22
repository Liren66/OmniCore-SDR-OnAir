// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tool windows that belong together share one window with a tab each (5.3): the saved, known and satellite frequencies, everything that alerts,
// the recordings with their schedule and pictures, and so on. Each tool keeps its own "is open" flag (App::memoryOpen ...), so the shortcuts, the
// command palette, the buttons elsewhere and the saved workspaces keep working: setting a flag brings that tool's tab to the front. At most one
// flag of a group is set at a time.
#pragma once
struct App;

enum class WinGroup { Frequencies, Alerts, Recordings, History, InView, SignalLab, Data, Generators, Sharing, Count };

void windowGroupsTick(App& a);                       // once per frame, before the tool windows: one tab per group, the tab that was clicked
bool windowGroupOpen(const App& a, WinGroup g);
void windowGroupShow(App& a, WinGroup g, bool open);   // opens the group on the tab it was last on, or closes it

// In place of ImGui::Begin() in a tool window's code: opens the group's window, draws its tabs and returns true when this tool draws its content.
// ImGui::End() follows in either case, as after Begin().
bool toolTabBegin(App& a, bool App::* flag);
void windowGroupTabs(App& a, WinGroup g);   // only the row of tabs, for a window that is already open (ui/own_window.cpp)
