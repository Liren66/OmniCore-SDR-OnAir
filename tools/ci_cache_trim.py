#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""Cap a merged ccache directory at a size before it is saved (docs/CI-FAST.md "Cache budget").

ccache-warm.yml's merge jobs join the last warm cache and the parts' new files without running ccache, so its own max_size never applies
there. This keeps the most recently used files (ccache sets a file's mtime when a build uses it) and deletes the oldest until the rest fits.
  tools/ci_cache_trim.py DIR SIZE      SIZE like 800M or 1G
"""
import os, sys

def parse(size):
    units = {"K": 1 << 10, "M": 1 << 20, "G": 1 << 30}
    return int(float(size[:-1]) * units[size[-1].upper()]) if size[-1].upper() in units else int(size)

def main():
    root, cap = sys.argv[1], parse(sys.argv[2])
    files = []
    for d, _, names in os.walk(root):
        for n in names:
            if n in ("stats", "ccache.conf", "CACHEDIR.TAG"):
                continue
            p = os.path.join(d, n)
            st = os.stat(p)
            files.append((st.st_mtime, st.st_size, p))
    files.sort(reverse=True)
    total, dropped, freed = 0, 0, 0
    for _, size, p in files:
        if total + size <= cap:
            total += size
        else:
            os.remove(p); dropped += 1; freed += size
    print("ccache trim: kept %d MB, deleted %d files (%d MB) over the %s cap" % (total >> 20, dropped, freed >> 20, sys.argv[2]))

if __name__ == "__main__":
    main()
