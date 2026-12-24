// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sets an environment variable in the test's own process, on every platform (Windows has no setenv). A test that plays a recording through
// the Engine calls noPace() before it starts: the file then plays as fast as the receiver takes it instead of at real time, which only
// waits (docs/CI-FAST.md, 5.4). A test that checks real-time behaviour (a clock, audio timing, dropped samples) must not.
#pragma once
#include <cstdlib>

inline void testSetEnv(const char* name, const char* value) {
#ifdef _WIN32
    _putenv_s(name, value);
#else
    setenv(name, value, 1);
#endif
}

inline void noPace() { testSetEnv("DECT2_NOPACE", "1"); }

// back to the radio's speed, for a part of a test that measures in time
inline void realPace() {
#ifdef _WIN32
    _putenv_s("DECT2_NOPACE", "");   // an empty value removes the variable
#else
    unsetenv("DECT2_NOPACE");
#endif
}
