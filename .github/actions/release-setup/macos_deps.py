#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""The prebuilt macOS dependency bundle (macos-deps.yml builds it, release-setup unpacks it).
  macos_deps.py id                       the bundle id: a short hash of macos-deps.txt, build_ffmpeg.sh and this script
  macos_deps.py get <key>                a line of macos-deps.txt (libs, tools, x86_64-homebrew-core)
  macos_deps.py pack <prefix> <out.tar.gz> <formula...>
      packs the installed kegs of the formulae and of all their runtime dependencies, their opt/ links and every link Homebrew made
      for them in the prefix (bin, lib, include, share, ...). Unpacked at the same prefix it is the same tree as brew install made:
      bottles are relocated to their prefix at install, so the paths inside (install names, .pc files) stay right. Each keg keeps its
      licence files (COPYING, LICENSE), which make_dmg.sh copies into the app."""
import hashlib
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
LINK_DIRS = ("bin", "sbin", "lib", "include", "share", "etc", "Frameworks", "opt")


def spec():
    out = {}
    for line in open(os.path.join(HERE, "macos-deps.txt"), encoding="utf-8"):
        line = line.strip()
        if line and not line.startswith("#"):
            k, v = line.split(":", 1)
            out[k.strip()] = v.strip()
    return out


def bundle_id():
    h = hashlib.sha256()
    for f in (os.path.join(HERE, "macos-deps.txt"), os.path.join(ROOT, "tools/package/build_ffmpeg.sh"), os.path.abspath(__file__)):
        h.update(open(f, "rb").read())
    return h.hexdigest()[:16]


def pack(prefix, out, names):
    deps = subprocess.run(["brew", "deps", "--formula", "--union", "--full-name", *names], check=True, capture_output=True, text=True).stdout.split()
    kegs = {}
    for n in sorted(set(names) | {d.rsplit("/", 1)[-1] for d in deps}):
        opt = os.path.join(prefix, "opt", n)
        if not os.path.exists(opt):
            print(f"note: {n} is not installed (an optional dependency), left out")
            continue
        kegs[n] = os.path.realpath(opt)
    roots = tuple(k + os.sep for k in kegs.values())
    paths = [os.path.relpath(k, prefix) for k in kegs.values()] + ["opt/" + n for n in kegs]
    paths += [os.path.join("etc", n) for n in kegs if os.path.isdir(os.path.join(prefix, "etc", n))]   # e.g. openssl@3's certificates
    for d in LINK_DIRS:
        for dirpath, dirnames, filenames in os.walk(os.path.join(prefix, d)):
            for e in dirnames + filenames:
                p = os.path.join(dirpath, e)
                if os.path.islink(p) and (os.path.realpath(p) + os.sep).startswith(roots):
                    paths.append(os.path.relpath(p, prefix))
    lst = out + ".list"
    with open(lst, "w") as f:
        f.write("\n".join(sorted(set(paths))) + "\n")
    for n, k in sorted(kegs.items()):
        print(f"{n} {os.path.basename(k)}")
    print(f"{len(kegs)} kegs, {len(paths)} paths")
    # a listed keg directory is packed whole; a listed link (no -h) only as the link, also one to a directory
    subprocess.run(["tar", "-czf", out, "-C", prefix, "-T", lst], check=True)


def main(argv):
    if argv[:1] == ["id"]:
        print(bundle_id())
    elif argv[:1] == ["get"] and len(argv) == 2:
        print(spec()[argv[1]])
    elif argv[:1] == ["pack"] and len(argv) >= 4:
        pack(argv[1], argv[2], argv[3:])
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
