#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""Merge the --cpu sweep TSVs of test_qa_sweep (cpu.yml) into one Markdown table (docs/CPU-4.1.md).

  cpu_table.py DIR      DIR holds cpu-<os>-<shard>[-cmp].tsv; prints the table, worst first, and the modes above 1.0 CPU s per s.
The TSVs of --wake (cpu.yml kind=wake; they have a column blocks_a) give the blocks per mode instead: after noise (A), the same with impulses (B)
and after a gap (C), and a column with the modes that decode under 90 % of the comparison ref's blocks in any of them, those first.
A -cmp file is the same measuring program built over the comparison ref's receivers (before); without one only one figure per OS.
"""
import csv, glob, os, sys

def load(pattern):
    rows = {}
    for p in sorted(glob.glob(pattern)):
        with open(p, newline="") as f:
            for r in csv.DictReader(f, delimiter="\t"):
                rows[r["id"]] = r
    return rows

def num(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError, TypeError):
        return None

def wake_flags(now, was):
    """What this branch's row does worse than the comparison ref's: under 90 % of its blocks in A, B or C, or a lock it no longer gets."""
    if was is None:
        return ["not measured on the comparison ref"]
    out = []
    if now["err"].strip() and not was["err"].strip():
        out.append(now["err"].strip())
    if now["snr"] != was["snr"] or now["rate"] != was["rate"]:
        out.append("not the same test signal")
    counted = False
    for c in "abc":
        n, w = num(now, "blocks_" + c), num(was, "blocks_" + c)
        counted = counted or (w or 0) > 0
        if (w or 0) > 0 and (n or 0) < 0.9 * w:
            out.append(f"{c.upper()} {100 * max(0, n or 0) / w:.3g} %")
    if not counted:   # a mode that counts no blocks: its lock is all there is
        out += [f"{c} lock lost" for c in "ABC" if c in was["locks"] and c not in now["locks"]]
    return out

def wake_table(oses, now, cmp):
    compared = any(cmp[o] for o in oses)
    lines, flagged = [], []
    for o in oses:
        for i, r in now[o].items():
            w = cmp[o].get(i)
            fl = wake_flags(r, w) if compared else []
            if fl and i not in flagged:
                flagged.append(i)
            def cell(k):
                v, b = int(r[k]), int(w[k]) if w else -1
                new = "-" if v < 0 else str(v)
                return f"{'-' if b < 0 else b} -> {new}" if w else new
            locks = f"{w['locks']} -> {r['locks']}" if w and w["locks"] != r["locks"] else r["locks"]
            lines.append((not fl, i, [i, r["name"], o, f"{float(r['rate']) / 1e6:.4g}", r["noise"], r["secs"], r["snr"], cell("blocks_a"), cell("blocks_b"), cell("blocks_c"),
                                      locks, r["state"] + (" " + r["err"].strip() if r["err"].strip() else ""), "**" + ", ".join(fl) + "**" if fl else ""]))
    print("| mode | name | OS | Msps | noise s | signal s | SNR dB | A noise, signal | B with impulses | C after a gap | lock | state | under 90 % |")
    print("|---|---|---|--:|--:|--:|--:|--:|--:|--:|---|---|---|")
    for _, _, line in sorted(lines, key=lambda x: x[:2]):
        print("| " + " | ".join(s if s.startswith("**") else s.replace("|", "\\|") for s in line) + " |")
    print()
    lost = sorted({i for o in oses for i in cmp[o] if i not in now[o]})
    print(f"{len({x[1] for x in lines})} modes; " + (f"worse than the comparison ref: {len(flagged)}" if compared else "no comparison ref"))
    print(",".join(sorted(flagged)))
    if lost:
        print("measured on the comparison ref only: " + ",".join(lost))

def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "."
    oses = [o for o in ("linux", "macos") if glob.glob(os.path.join(d, f"cpu-{o}-*.tsv"))]
    now = {o: {} for o in oses}
    for o in oses:   # the -cmp files are the comparison ref's
        for p in sorted(glob.glob(os.path.join(d, f"cpu-{o}-*.tsv"))):
            if p.endswith("-cmp.tsv"):
                continue
            now[o].update(load(p))
    cmp = {o: {} for o in oses}
    for o in oses:
        for p in sorted(glob.glob(os.path.join(d, f"cpu-{o}-*-cmp.tsv"))):
            cmp[o].update(load(p))
    if any("blocks_a" in r for o in oses for r in now[o].values()):
        return wake_table(oses, now, cmp)
    ids = sorted({i for o in oses for i in now[o]}, key=lambda i: -max((num(now[o].get(i, {}), "all") or 0) for o in oses))
    def cell(o, i, k):
        r = now[o].get(i)
        v = num(r, k) if r else None
        if v is None or v < 0:
            return ""
        c = cmp[o].get(i)
        b = num(c, k) if c else None
        return f"{b:.3f} -> {v:.3f}" if b is not None and b >= 0 else f"{v:.3f}"
    hdr = ["mode", "name", "Msps"]
    for o in oses:
        hdr += [f"{o} all threads", f"{o} busiest", f"{o} noise all", f"{o} noise busiest"]
    hdr += ["blocks", "busiest thread", "threads by CPU"]
    print("| " + " | ".join(hdr) + " |")
    print("|" + "|".join(["---", "---", "--:"] + ["--:"] * (4 * len(oses)) + ["--:", "---", "---"]) + "|")
    over = []
    for i in ids:
        any_r = next(now[o][i] for o in oses if i in now[o])
        line = [i, any_r["name"], f"{float(any_r['rate']) / 1e6:.4g}"]
        hi = False
        for o in oses:
            line += [cell(o, i, "all"), cell(o, i, "busiest"), cell(o, i, "noise_all"), cell(o, i, "noise_busiest")]
            r = now[o].get(i)
            if r and any((num(r, k) or 0) > 1.0 for k in ("all", "busiest", "noise_all", "noise_busiest")):
                hi = True
        line += [any_r["blocks"] + ("" if any_r["locked"] == "1" else " (no lock)") + (" " + any_r["err"].strip() if any_r["err"].strip() else ""),
                 any_r["busiest_name"], any_r["top"]]
        if hi:
            over.append(i)
        print("| " + " | ".join(s.replace("|", "\\|") for s in line) + " |")
    print()
    print(f"{len(ids)} modes; above 1.0 CPU s per s of signal (all threads or busiest, signal or noise alone, either OS): {len(over)}")
    print(", ".join(over))

if __name__ == "__main__":
    main()
