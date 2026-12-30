// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Loading a DLL by a UTF-8 path. The ANSI calls read it in the system's code page, so a codec or radio library in a folder with letters
// outside ASCII (C:\Users\Łukasz\OnAir) was not found.
#pragma once
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "u8file.h"
#include <windows.h>
#include <string>

namespace dect2 {

// A full path: the libraries it needs in turn are looked for in its own folder first. A bare name goes through the usual search.
// GetLastError() is that of the failed load.
inline HMODULE loadLibraryU8(const std::string& p) {
    const bool full = p.find_first_of("\\/") != std::string::npos;
    if (HMODULE h = LoadLibraryExW(u8file(p).c_str(), nullptr, full ? LOAD_WITH_ALTERED_SEARCH_PATH : 0)) return h;
    // a path that is not UTF-8 came from an ANSI call (a registry value, an environment variable)
    return u8valid(p) == p ? nullptr : LoadLibraryExA(p.c_str(), nullptr, full ? LOAD_WITH_ALTERED_SEARCH_PATH : 0);
}

}  // namespace dect2
#endif
