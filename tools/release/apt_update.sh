#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# apt-get update on a GitHub machine without the package servers OnAir installs nothing from (Microsoft's, Azure's command line, browsers):
# one of them refusing a request (403, 2026-12-16) failed the whole update four times in a row, and with it a release build.
set -eu
cd /etc/apt/sources.list.d 2>/dev/null && for f in *; do
  [ -f "$f" ] || continue
  if grep -qE 'packages\.microsoft\.com|dl\.google\.com|packages\.mozilla\.org' "$f"; then sudo rm -f "$f"; echo "apt: left out $f"; fi
done
cd / && sudo apt-get update "$@"
