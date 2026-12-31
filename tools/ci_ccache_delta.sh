#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# What a branch's quick.yml runs compiled, handed from one run to the next (docs/CI-FAST.md, 5.6).
# The shared warm cache (ccache-warm.yml on main) is restored read-only. The files a run adds to it are its "delta". GitHub's cache store
# has 10 GB for the whole repository, and ten branches' deltas pushed main's warm caches out of it, so from 5.4 on a branch saved nothing
# and compiled its own changes again in every run (385 files, 15 minutes, on fix56-bugs). A run artifact does not count against those 10 GB:
# each run uploads its delta as the artifact ccache-delta-<os>, kept for 3 days, and the branch's next run starts from the newest one.
#
#   tools/ci_ccache_delta.sh fetch <os> <branch> <tar>   download the newest delta of this branch; in a branch's first run the largest
#                                                        of the newest ones of the other branches: ccache only takes what matches exactly
#   tools/ci_ccache_delta.sh restore <tar>               lay the delta (may be missing) over $CCACHE_DIR, list the files present now
#   tools/ci_ccache_delta.sh collect <tar>               the new files, and those of the old delta used in the last 2 days, as one file
set -euo pipefail
D=${CCACHE_DIR:-.ccache}
W=$PWD
list() { (cd "$D" && find . -type f ! -name stats ! -name '*.lock' ! -name CACHEDIR.TAG ! -path './tmp/*' | LC_ALL=C sort); }
case "${1:-}" in
  fetch)
    os=${2:?os} branch=${3:?branch} out=${4:?tar}
    # one request: every branch's artifact has the same name; only artifacts made by this repository's own branches, never a fork's
    runs=$(gh api "repos/$GITHUB_REPOSITORY/actions/artifacts?name=ccache-delta-$os&per_page=100" --jq \
      '[.artifacts[]|select((.expired|not) and .workflow_run.head_repository_id==.workflow_run.repository_id)]|sort_by(.created_at)|reverse|.[]|"\(.workflow_run.id) \(.workflow_run.head_branch) \(.size_in_bytes)"' || true)
    run=$(awk -v b="$branch" '$2==b{print $1; exit}' <<< "$runs")
    from=$branch   # the file is called .ccache-delta.tar: a * does not find it
    # A new branch starts from code other branches have compiled already, often far from main's warm cache (feat59: 20 % hits on Windows, 45 minutes)
    if [ -z "$run" ]; then read -r run from < <(awk 'NR<=12 && $3>m {m=$3; r=$1" "$2} END{print r}' <<< "$runs") || true; fi
    if [ -z "$run" ]; then echo "no delta for $branch on $os yet"; exit 0; fi
    rm -rf .ccache-fetch
    if gh run download "$run" -R "$GITHUB_REPOSITORY" -n "ccache-delta-$os" -D .ccache-fetch; then
      mv "$(find .ccache-fetch -name '*.tar' | head -n 1)" "$out"; echo "delta of $from (run $run): $(du -h "$out" | cut -f1)"
    else echo "the delta of run $run could not be read: only the warm cache"; fi
    rm -rf .ccache-fetch
    ;;
  restore)
    mkdir -p "$D"
    if [ -f "${2:?tar}" ] && tar -tf "$2" > "$W/.ccache-delta-old.tmp" 2>/dev/null; then
      { grep -v '/$' "$W/.ccache-delta-old.tmp" || true; } | LC_ALL=C sort > "$W/.ccache-delta-old.lst"
      tar -xf "$2" -C "$D"
    else
      : > "$W/.ccache-delta-old.lst"
    fi
    rm -f "$2" "$W/.ccache-delta-old.tmp"
    list > "$W/.ccache-before.lst"
    echo "ccache: $(wc -l < "$W/.ccache-before.lst") files, of them $(wc -l < "$W/.ccache-delta-old.lst") from the delta"
    ;;
  collect)
    out=${2:?tar}
    rm -f "$out"
    [ -f "$W/.ccache-before.lst" ] || { echo "ccache delta: no restore list, nothing collected"; exit 0; }
    list > "$W/.ccache-after.lst"
    # ccache sets a file's time when it is used: what no run used for 2 days belongs to code that has changed since
    (cd "$D" && find . -type f -mtime -2 | LC_ALL=C sort) > "$W/.ccache-used.lst"
    { LC_ALL=C comm -13 "$W/.ccache-before.lst" "$W/.ccache-after.lst"
      LC_ALL=C comm -12 "$W/.ccache-delta-old.lst" "$W/.ccache-after.lst" | LC_ALL=C comm -12 - "$W/.ccache-used.lst"; } | LC_ALL=C sort -u > "$W/.ccache-delta.lst"
    n=$(wc -l < "$W/.ccache-delta.lst" | tr -d ' ')
    if [ "$n" -gt 0 ]; then
      tar -cf "$out" -C "$D" -T "$W/.ccache-delta.lst"
      [ -z "${GITHUB_OUTPUT:-}" ] || echo "files=$n" >> "$GITHUB_OUTPUT"   # quick.yml uploads only a non-empty delta
      echo "ccache delta: $n files, $(du -h "$out" | cut -f1)"
    else echo "ccache delta: nothing new"; fi
    ;;
  *) echo "usage: $0 fetch <os> <branch> <tar> | restore <tar> | collect <tar>" >&2; exit 2 ;;
esac
