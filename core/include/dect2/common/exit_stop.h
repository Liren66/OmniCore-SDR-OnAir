// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Work that may still be running when the program is closed. A panel that starts a thread says next to it how that thread ends:
//
//   const dect2::exitstop::AtExit gStop(stopSweep);          // namespace scope, after the state
//
// and the orderly shutdown calls runAll() before anything is torn down. Left to the static destructors, a thread that is still joinable ends
// the program with std::terminate, and one that was detached goes on using objects that no longer exist (a condition variable destroyed while
// a thread waits on it can also hang the exit). quitting() is set first: a download or a wait that looks at it ends at once.
#pragma once
#include <atomic>
#include <exception>
#include <vector>

namespace dect2 {
namespace exitstop {

inline std::atomic<bool>& quitting() { static std::atomic<bool> q{false}; return q; }

// A long calculation calls point() in its loops: once the program is closing it ends there by an exception, which the worker that started it
// catches. The program then closes at once instead of after the calculation (minutes, for a search on a slow computer).
struct Quitting : std::exception { const char* what() const noexcept override { return "the program is closing"; } };
inline void point() { if (quitting().load(std::memory_order_relaxed)) throw Quitting(); }

inline std::vector<void (*)()>& stops() { static std::vector<void (*)()> v; return v; }

struct AtExit { explicit AtExit(void (*stop)()) { stops().push_back(stop); } };

inline void runAll() {
    quitting() = true;
    std::vector<void (*)()> v;
    v.swap(stops());   // each one once
    for (auto f : v) f();
}

}  // namespace exitstop
}  // namespace dect2
