#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""near and far are macros in the Windows headers, so no variable or function in app/ may have those names: a grouped build puts the
headers in front of every file, and only the Windows build then fails. Core files do not see the headers and are not checked."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
NAME = re.compile(r"\b(?:near|far)\b\s*(?:[(=,;\[<>.)]|&&|\|\|)")
TEXT = re.compile(r'"(?:[^"\\]|\\.)*"|//.*')


def bad(line):
    return NAME.search(TEXT.sub("", line)) is not None


def main():
    if "--self-test" in sys.argv:
        ok = bad("bool near(int a);") and bad("if (!near(a, b)) {") and bad("int far = 2;") and not bad('tr("near (far)");') and not bad("x = 1;   // near (0)")
        print("self-test", "passed" if ok else "FAILED")
        return 0 if ok else 1
    found = [f"{p.relative_to(ROOT)}:{i}: {l.strip()[:120]}" for p in sorted((ROOT / "app").rglob("*")) if p.suffix in (".cpp", ".h", ".mm")
             for i, l in enumerate(p.read_text(encoding="utf-8", errors="replace").splitlines(), 1) if bad(l)]
    print("\n".join(found) if found else "no near / far as a name in app/")
    return 1 if found else 0


sys.exit(main())
