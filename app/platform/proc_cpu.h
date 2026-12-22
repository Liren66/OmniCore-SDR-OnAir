// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OnAir's own process CPU time (user + system, seconds) and memory in use (bytes, 0 when unknown), one function per platform (proc_cpu.cpp).
// The status line reads both once a second.
#pragma once
#include <cstdint>

namespace plat {
double processCpuSeconds();
uint64_t processMemoryBytes();
}
