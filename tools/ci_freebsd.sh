#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# The FreeBSD job of quick.yml, run inside its virtual machine: configures, builds the targets in $TARGETS (the program when empty) and the
# tests named in $TESTS, and lists every file that does not compile (docs/BUILD.md has the packages).
set -e
targets="$TARGETS"
for t in $TESTS; do targets="$targets test_$t"; done
[ -n "$targets" ] || targets=dect2
# shellcheck disable=SC2086
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DDECT2_BUILD_APP=ON -DDECT2_BUILD_TESTS=ON -DDECT2_CCACHE=OFF $CMAKE_ARGS > configure.log 2>&1 || { tail -60 configure.log; exit 1; }
grep -E "not found|Rust|TLS|FFmpeg" configure.log | head -40 || true
# shellcheck disable=SC2086
if ! ninja -C build -k 0 $targets > build.log 2>&1; then
  grep -E "error:|undefined (symbol|reference)" build.log | sort -u | head -150
  echo "files that failed: $(grep -c '^FAILED' build.log)"
  exit 1
fi
for t in $TESTS; do ctest --test-dir build -R "^$t\$" --output-on-failure --timeout 900; done
[ ! -x build/dect2 ] || file build/dect2
