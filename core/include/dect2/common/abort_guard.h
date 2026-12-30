// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A decoder library the user installed can call abort() on data it did not expect (a failed assertion in FFmpeg's AC-4 decoder, #650). That ends the
// whole program. Work handed to such a library runs through here instead: an abort() on this thread ends only that work.
#pragma once

namespace dect2 {

// Runs work(arg). True: it returned. False: it called abort(); everything the library was holding is in an unknown state then and must be given up
// (leaked), never freed or used again. work must not own C++ objects with destructors: they would not run, and must not
// call runGuarded itself (one piece of work runs at a time). An abort() anywhere else still ends the
// program with its crash report.
bool runGuarded(void (*work)(void*), void* arg);

template <class F> bool runGuarded(F& f) { return runGuarded([](void* p) { (*static_cast<F*>(p))(); }, &f); }

}  // namespace dect2
