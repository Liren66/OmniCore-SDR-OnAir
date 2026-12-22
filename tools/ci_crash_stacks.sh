#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# Runs the tests that crashed in the last ctest run again under gdb (up to 5 times each) and prints the stack of every thread.
# Usage: tools/ci_crash_stacks.sh BUILD_DIR   (Windows, MSYS2 shell; installs gdb)
set -uo pipefail
B=$1
L=$B/Testing/Temporary/LastTest.log
[ -f "$L" ] || exit 0
NAMES=$(tr -d '\r' < "$L" | awk '/^[0-9]+\/[0-9]+ Test(ing)?: /{t=$NF} /SEGFAULT|SegFault|Exception:|Access violation/{print t}' | sort -u)
[ -n "$NAMES" ] || NAMES=$(tr -d '\r' < "$B/Testing/Temporary/LastTestsFailed.log" 2>/dev/null | cut -d: -f2)
[ -n "$NAMES" ] || exit 0
command -v gdb > /dev/null || pacman -S --noconfirm --needed mingw-w64-ucrt-x86_64-gdb > /dev/null
for t in $NAMES; do
  mapfile -t CMD < <(ctest --test-dir "$B" --show-only=json-v1 -R "^$t\$" | python3 -c '
import json, sys
for t in json.load(sys.stdin)["tests"]:
    print("\n".join(t.get("command", [])))' | tr -d '\r')
  [ "${#CMD[@]}" -gt 0 ] || continue
  for n in 1 2 3 4 5; do
    echo "== $t under gdb, try $n"
    (cd "$B" && timeout 600 gdb -nx -batch -ex 'set pagination off' -ex run -ex 'bt 40' -ex 'info registers rip rsp' -ex 'x/6i $pc' -ex 'thread apply all bt 16' --args "${CMD[@]}") > gdb.txt 2>&1
    if grep -qE 'SIGSEGV|SIGABRT|received signal' gdb.txt; then
      # from the signal on: the crashed thread's stack comes first, then every thread's
      awk '/received signal/{on=1} on' gdb.txt | grep -vE '^\[(New|Thread)' | cut -c1-400 | head -n 600; break
    fi
    tail -n 3 gdb.txt
  done
done
exit 0
