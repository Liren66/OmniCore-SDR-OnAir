#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Where the time of a Ninja build went:  python3 tools/build_times.py <build folder> [lines]

Reads .ninja_log: wall time, processor-seconds per kind of step (the receiver library, the app, libraries, links ...) and the slowest files."""
import collections
import os
import re
import sys


def kind(out):
    if "cmake_pch" in out:
        return "precompiled headers"
    m = re.match(r"CMakeFiles/([^/]+)\.dir/", out)
    if out.endswith((".o", ".obj")):
        if m and re.match(r"(test|bench)_", m.group(1)):
            return "compile the test programs"   # about 2,400 one-file targets: one line, not one each
        return "compile " + (m.group(1) if m else out.split("/")[0])
    return "generate" if out.endswith((".h", ".cpp", ".inc", ".c", ".cxx")) else "other (archives, links, cargo)"


def main():
    build, n = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 25
    steps = {}
    with open(os.path.join(build, ".ninja_log"), encoding="utf-8") as f:
        for line in f:
            p = line.rstrip("\n").split("\t")
            if len(p) >= 4 and p[0].isdigit():
                steps[(p[0], p[1], p[4] if len(p) > 4 else p[3])] = (int(p[0]) / 1000, int(p[1]) / 1000, p[3])
    if not steps:
        sys.exit("no steps in .ninja_log")
    rows = list(steps.values())
    wall = max(r[1] for r in rows) - min(r[0] for r in rows)
    work = sum(r[1] - r[0] for r in rows)
    print(f"wall {wall / 60:.1f} min, {work / 60:.1f} min of steps, {work / wall:.1f} at once on {os.cpu_count()} processors, {len(rows)} steps")
    tot, cnt = collections.Counter(), collections.Counter()
    for a, b, out in rows:
        tot[kind(out)] += b - a
        cnt[kind(out)] += 1
    for k, v in tot.most_common(15):
        print(f"  {v / 60:7.1f} min  {cnt[k]:5d} steps  {v / cnt[k]:6.1f} s each  {k}")
    print("slowest steps:")
    for a, b, out in sorted(rows, key=lambda r: r[0] - r[1])[:n]:
        print(f"  {b - a:7.1f} s  ends at {b / 60:5.1f} min  {out}")


if __name__ == "__main__":
    main()
