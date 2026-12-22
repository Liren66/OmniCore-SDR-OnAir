// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The second precompiled header for the test programs (end of CMakeLists.txt): only the tests whose own files include the engine use it.
// engine.h brings in about 55,000 lines of project headers, two thirds of all the header reading of the tests; read once here instead.
// A change behind engine.h compiles those tests again either way, so this one costs nothing extra in the cache.

#include "onair_test_pch.h"
#include "dect2/engine/engine.h"
