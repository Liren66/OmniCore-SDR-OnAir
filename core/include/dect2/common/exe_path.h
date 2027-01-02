// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The running program's own file path as UTF-8 ("" when the system cannot tell).
// On Windows, GetModuleFileNameW is used so non-ASCII/Chinese directories never depend on the ANSI code page.
#pragma once
#include <string>
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace dect2 {
inline std::string exePathWin(HMODULE mod = nullptr) {
    std::wstring buf(1024, L'\0');
    for (;;) {
        const DWORD n = GetModuleFileNameW(mod, buf.data(), (DWORD)buf.size());
        if (n == 0) return {};
        if (n < buf.size() - 1) {
            buf.resize(n);
            break;
        }
        if (buf.size() >= 32768) return {};
        buf.resize(buf.size() * 2);
    }
    const int need = WideCharToMultiByte(CP_UTF8, 0, buf.data(), (int)buf.size(), nullptr, 0, nullptr, nullptr);
    if (need <= 0) return {};
    std::string out((size_t)need, '\0');
    WideCharToMultiByte(CP_UTF8, 0, buf.data(), (int)buf.size(), out.data(), need, nullptr, nullptr);
    return out;
}
}  // namespace dect2
#elif !defined(__APPLE__)
#include <unistd.h>
#if defined(__FreeBSD__) || defined(__DragonFly__)
#include <sys/types.h>
#include <sys/sysctl.h>
#endif

namespace dect2 {
inline std::string exePathPosix() {
    char p[4096];
#if defined(__FreeBSD__) || defined(__DragonFly__)   // no /proc there unless it is mounted
    int mib[4] = {CTL_KERN, KERN_PROC, KERN_PROC_PATHNAME, -1};
    size_t n = sizeof p;
    return sysctl(mib, 4, p, &n, nullptr, 0) == 0 && n > 1 ? std::string(p) : std::string();
#else
    const ssize_t n = readlink("/proc/self/exe", p, sizeof p);
    return n > 0 && (size_t)n < sizeof p ? std::string(p, (size_t)n) : std::string();
#endif
}
}  // namespace dect2
#endif
