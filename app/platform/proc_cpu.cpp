// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "proc_cpu.h"
#include <cstdint>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#include <unistd.h>
#include <cstdio>
#ifdef __APPLE__
#include <mach/mach.h>
#endif
#endif

namespace plat {
#ifdef _WIN32
double processCpuSeconds() {
    FILETIME c, e, k, u;
    if (!GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u)) return 0;
    return (((uint64_t)k.dwHighDateTime << 32 | k.dwLowDateTime) + ((uint64_t)u.dwHighDateTime << 32 | u.dwLowDateTime)) * 1e-7;
}
uint64_t processMemoryBytes() {
    PROCESS_MEMORY_COUNTERS m;   // K32GetProcessMemoryInfo is in kernel32: no psapi.lib to link
    return K32GetProcessMemoryInfo(GetCurrentProcess(), &m, sizeof m) ? (uint64_t)m.WorkingSetSize : 0;
}
#else
double processCpuSeconds() {
    struct rusage ru;
    if (getrusage(RUSAGE_SELF, &ru) != 0) return 0;
    return ru.ru_utime.tv_sec + ru.ru_stime.tv_sec + (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec) * 1e-6;
}
uint64_t processMemoryBytes() {
#ifdef __APPLE__
    task_vm_info_data_t v;   // the footprint Activity Monitor shows
    mach_msg_type_number_t n = TASK_VM_INFO_COUNT;
    return task_info(mach_task_self(), TASK_VM_INFO, (task_info_t)&v, &n) == KERN_SUCCESS ? (uint64_t)v.phys_footprint : 0;
#else
    unsigned long long total = 0, resident = 0;
    if (FILE* f = std::fopen("/proc/self/statm", "r")) {
        if (std::fscanf(f, "%llu %llu", &total, &resident) != 2) resident = 0;
        std::fclose(f);
    }
    return resident * (uint64_t)sysconf(_SC_PAGESIZE);
#endif
}
#endif
}  // namespace plat
