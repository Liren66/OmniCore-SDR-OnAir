#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Has this commit passed the release's tests? Prints one line:
#   green           a ci.yml run "CI full long (release check)" on the commit succeeded
#   running <id>    none succeeded yet, run <id> of that kind is still going
#   none            neither: start one with  gh workflow run ci.yml -R <repo> --ref <branch> -f scope=full -f long=true
# The release check is ci.yml dispatched with scope=full and long=true (its run-name says so): every test, the slow tier, the long form and
# the macOS click-through, as a v* tag ran them before 5.4. Tags no longer start ci.yml (its full run competed with the release's own jobs
# for the 20 runners: docs/CI-FAST.md), so tools/release/release.sh and release.yml on a tag ask this first.
#
#   tools/release/ci_full_state.sh <owner/repo> <sha>
set -eu
REPO=${1:?usage: ci_full_state.sh <owner/repo> <sha>}; SHA=${2:?usage: ci_full_state.sh <owner/repo> <sha>}
TITLE="CI full long (release check)"   # ci.yml run-name for workflow_dispatch with scope=full long=true
gh run list --repo "$REPO" --workflow ci.yml --commit "$SHA" --limit 50 --json databaseId,conclusion,status,displayTitle \
  --jq "[.[]|select(.displayTitle==\"$TITLE\")] as \$r
        | if any(\$r[]; .conclusion==\"success\") then \"green\"
          else ([\$r[]|select(.status!=\"completed\")|.databaseId]|first) as \$id | if \$id then \"running \(\$id)\" else \"none\" end end"
