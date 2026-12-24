// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The lowest level at which a receiver still decodes: from `start` down in steps of `step`, until two levels in a row fail. The same answer as
// trying every level, with fewer runs: first in strides of about 4 dB down to the last stride that decodes, then every level below it. (A single level that
// fails between two that decode never changed the answer.)
#pragma once
#include <algorithm>
#include <cmath>
#include <map>

namespace testutil {

// passes(level): one run. Returns 99 when neither of the two levels at the top decodes.
template <class Pass> double lowestPass(double start, double step, Pass passes) {
    std::map<int, bool> seen;   // by step count below `start`: no level is run twice
    auto ok = [&](int i) { const auto it = seen.find(i); return it != seen.end() ? it->second : (seen[i] = passes(start - i * step)); };
    const int stride = std::max(2, (int)std::lround(4 / step));
    int at = 0;
    while (start - (at + stride) * step > 0 && ok(at + stride)) at += stride;
    double last = 99;
    int fails = 0;
    for (int i = at; start - i * step > 0; i++) {
        if (ok(i)) { last = start - i * step; fails = 0; } else if (++fails >= 2) break;
    }
    return last;
}

} // namespace testutil
