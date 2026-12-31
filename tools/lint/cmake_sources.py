#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Every core/src/**/*.cpp is part of the build: named in CMakeLists.txt, or in a folder whose files are all taken (file(GLOB ...), or a mode of
DECT2_MODES). A new file left out compiles in the early check and then fails at the link of every program that needs it, minutes later.
The same for every test program: one that is not registered never runs."""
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
# Every tests/**/test_*.cpp is a test: named in CMakeLists.txt, itself or through a loop over names, or
# tests/<mode>/test_<mode>_*.cpp of a mode. A test left out never runs, and nothing says so.
tests = [f for f in subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "tests"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split("\n")
         if os.path.basename(f).startswith("test_") and f.endswith(".cpp") and os.path.exists(os.path.join(ROOT, f))]
tglobs = [m.group(0) for m in re.finditer(r"tests/[\w/]+/\w*\*\.cpp", text)]
words = set(re.findall(r"[\w/]+", text))
# the loops: tests/real/test_real_${m}.cpp takes a file when what stands for ${m} is a word of CMakeLists.txt
loops = [re.compile("([\\w/]+)".join(re.escape(x) for x in re.split(r"\$\{\w+\}", t)))
         for t in set(re.findall(r"(?<=[\s/])tests/[\w/${}]*\$\{\w+\}[\w/${}]*\.cpp", text))]
for f in tests:
    if f in text or any(fnmatch.fnmatch(f, g) for g in tglobs) or (f[6:].split("/")[0] in modes and re.fullmatch(r"tests/(\w+)/test_\1_\w+\.cpp", f)):
        continue
    if any(m and set(m.groups()) <= words for m in (t.fullmatch(f) for t in loops)):
        continue
    bad.append(f)
if len(tests) < 1000:
    sys.exit("cmake_sources: could not read the list of tests")
# The other way round: a mode's test that is also listed by hand is defined twice, and CMake stops there
twice = [m.group(2) for m in re.finditer(r"add_executable\(\s*(test_\w+)\s+(tests/(\w+)/(test_\3_\w+)\.cpp)", text)
         if m.group(1) == m.group(4) and m.group(3) in modes and not re.fullmatch(r"test_([a-z0-9]+_proto_rs|dmr_(key|basic))", m.group(4))]
for f in bad:
    print(f"{f}: not in CMakeLists.txt")
for f in twice:
    print(f"{f}: listed by hand in CMakeLists.txt, but a mode's tests/<mode>/test_<mode>_*.cpp are found by themselves: remove the lines")
print(f"cmake sources: {len(files)} files and {len(tests)} tests, {len(bad)} left out")
sys.exit(1 if bad or twice else 0)
