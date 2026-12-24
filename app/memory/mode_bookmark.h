// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The settings of a mode inside a bookmark (mode_bookmark.cpp)
#pragma once
#include "../app.h"
#include <map>
#include <string>

std::map<std::string, std::string> modeSettingsOf(const App& a, int family, bool fm);   // the mode's settings as they are now, as bookmark options; empty when the mode was not opened yet
int modeSettingsCount(const std::map<std::string, std::string>& options);               // how many of a bookmark's options are such settings
void modeSettingsDrop(std::map<std::string, std::string>& options);
bool modeSettingsRecall(App& a, const std::map<std::string, std::string>& options);     // the mode is set already; true: something changed that a running receiver reads at its start
void modeSettingsSettle(App& a);                                                        // after a recall with the receiver stopped, before it starts
void modeSettingsFrame(App& a);                                                         // every frame, after the mode's tick

// prefs.cpp: the settings the App itself keeps, by the start of their names
void appSettingsCapture(const App& a, const char* prefix, std::map<std::string, std::string>& out);
bool appSettingsApply(App& a, const char* prefix, std::map<std::string, std::string>& want);   // takes what it knows out of `want`; true: something changed

// the bookmarks on the spectrum (memory_edit.cpp and bookmarks_ui.cpp)
void bookmarkAddAt(App& a, double mhz);        // a new bookmark at this frequency with the open mode and its settings, in the edit dialog
void bookmarkMenu(App& a, uint64_t id);        // the menu items for one bookmark: open, edit, keep the current settings, delete
void bookmarkDialogs();                        // once a frame, outside every window
