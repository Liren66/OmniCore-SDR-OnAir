// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ONAIR_VERSION, the version the program reports, for the files that show or send it. CMake writes the number into onair_version_gen.h
// (CMakeLists.txt). It used to be on the command line of every file, so a new version number compiled all 3,000 again.
#pragma once
#ifndef ONAIR_VERSION
#if __has_include("onair_version_gen.h")
#include "onair_version_gen.h"
#else
#define ONAIR_VERSION "dev"   // a build without our CMakeLists.txt
#endif
#endif
