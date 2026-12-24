#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Every core/src/**/*.cpp is part of the build: named in CMakeLists.txt, or in a folder whose files are all taken (file(GLOB ...), or a mode of
DECT2_MODES). A new file left out compiles in the early check and then fails at the link of every program that needs it, minutes later."""
import fnmatch
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
text = open(os.path.join(ROOT, "CMakeLists.txt"), encoding="utf-8").read()
text = "\n".join(l for l in text.split("\n") if not l.lstrip().startswith("#"))
modes = set()
for m in re.finditer(r"(?:set|list)\(\s*(?:APPEND\s+)?DECT2_MODES\b([^)]*)\)", text):
    modes |= set(m.group(1).split())
globs = [m.group(0) for m in re.finditer(r"core/src/[\w/]+/\w*\*\.cpp", text)]
files = subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "core/src"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split("\n")
bad = []
for f in files:
    if not f.endswith(".cpp") or not os.path.exists(os.path.join(ROOT, f)):
        continue
    folder = os.path.dirname(f)
    if any(os.path.dirname(g) == folder and fnmatch.fnmatch(f, g) for g in globs) or (folder.startswith("core/src/") and folder[9:] in modes) or f in text:
        continue
    bad.append(f)
if not modes or len(files) < 500:
    sys.exit("cmake_sources: could not read DECT2_MODES or the list of files")
for f in bad:
    print(f"{f}: not in CMakeLists.txt")
print(f"cmake sources: {len(files)} files, {len(bad)} left out")
sys.exit(1 if bad else 0)
