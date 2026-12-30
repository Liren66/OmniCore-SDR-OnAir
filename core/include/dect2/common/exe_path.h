// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The running program's own file on Linux and the BSDs ("" when the system cannot tell). macOS and Windows have their own calls, at the places
// that need them.
#pragma once
#if !defined(_WIN32) && !defined(__APPLE__)
#include <string>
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
}
#endif
