#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare two local HimaxDrag headers on continuous corners, without fetching pins."""
import argparse
import csv
import hashlib
from itertools import product
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

TEST = Path(__file__).resolve()
HEADER = "board/gaokun3/native/Himax/HimaxDrag.h"
TURNS = ("axial90", "oblique90", "oblique_axis", "obtuse", "acute", "reverse")
CONTROLS = ("straight", "fine")


def run(root, work, label, header, sanitize):
    hx = (root / HEADER).parent
    folder = work / label
    folder.mkdir()
    data = header.read_bytes()
    print(label, hashlib.sha256(data).hexdigest())
    (folder / "HimaxDrag.h").write_bytes(data)
    exe = folder / "corners.exe"

    def replay(flags):
        subprocess.run([os.environ.get("CC", "clang"), "-std=gnu11", "-DGK3_MAIN=1",
                        "-Wall", "-Wextra", "-Werror", *flags, "-I", folder, "-I", work,
                        "-I", hx, "-I", root / "tests", TEST.with_suffix(".c"),
                        hx / "HimaxFrame.c", work / "hx-algo.c", "-o", exe], cwd=work, check=True)
        return tuple(subprocess.check_output([exe, *args], cwd=work, timeout=90)
                     for args in ([], ["--trim"]))

    result = replay(["-O2"])
    if sanitize:
        assert result == replay(["-O1", "-fsanitize=undefined", "-fsanitize-trap=undefined"])
    table = {}
    for row in csv.DictReader(result[0].decode().splitlines()):
        key = (row.pop("kind"), *(int(row.pop(k)) for k in ("dt", "noise", "window")))
        assert key not in table
        table[key] = {k: int(v) for k, v in row.items()}
    expected = {(kind, dt, amp, w) for kind in TURNS + CONTROLS for dt in range(4)
                for amp in (0, 1, 3) for w in (3, 12)}
    assert set(table) == expected
    for (kind, dt, amp, w), row in table.items():
        assert row["n"] == 8 * 3 * (1 if kind == "fine" else 3) * 2 * (4 if amp else 1) * w
    return table, result[1]


def check_trim(before, current):
    # Keep all seven possible release prefixes. A mean improvement must not
    # hide the loss of a previously exact correction, even at a rate change.
    keys = product(range(6), range(8), range(1, 10), range(8), range(1, 6), range(4))
    totals = [[0]*5 for _ in range(2)]
    lost, gained = [0]*7, [0]*7
    changes = assisted = worse = single = count = 0
    step_worse = [0, 0]
    first = None

    def rows(data):
        lines = iter(data.splitlines())
        assert next(lines) == b"in,out,dt,o,n,dir,turn,step,trim,trimstep,back,hitmask,state,assisted"
        for line in lines:
            row = tuple(map(int, line.split(b",")))
            assert len(row) == 14 and 0 <= row[11] < 128 and row[13] in (0, 1)
            yield row

    for k, a, b in zip(keys, rows(before), rows(current), strict=True):
        assert k == a[:6] == b[:6]
        count += 1
        if k[4] == 1:
            single += a != b
        changes += a[12] != b[12]
        if not k[5]:
            assisted += b[13]
        for r, sums in zip((a, b), totals):
            # The four correction directions share their entire turn prefix.
            for i in range(0 if not k[5] else 2, 5):
                sums[i] += r[6+i]
        worse += b[6] > a[6] or b[8] > a[8] or b[10] > a[10]
        step_worse[0] += not k[5] and b[7] > a[7]
        step_worse[1] += b[9] > a[9]
        for i in range(7):
            left, right = (r[11] >> i & 1 for r in (a, b))
            lost[i] += left > right
            gained[i] += left < right
            if left > right and first is None:
                first = k, i+1
    print("turn and correction SSE (position, step), correction backwards", totals)
    print("prefixes lost", lost, "gained", gained, "first loss", first)
    print("changed primary filter", changes, "single-step differences", single,
          "worse position or backwards count", worse, "worse step SSE", step_worse)
    print("assisted blank, lift and slot reuse checks", assisted)
    assert not any(lost) and not changes and not worse and not single, (lost, changes, worse, single)
    assert assisted > 0 and sum(gained) > 0
    assert all(b <= a for a, b in zip(*totals)), totals
    print("PASS continuous one-pixel corrections", count, "paths/build")


def compare(a, b):
    for key in a:
        if key[0] in CONTROLS:
            assert a[key] == b[key], key

    def reduce_rows(table, keys):
        n, pos, step, wrong = (sum(table[k][f] for k in keys) for f in ("n", "sse", "step", "wrong"))
        peak = max(table[k]["peak"] for k in keys)
        print(f"{n:6} {math.sqrt(pos/n):.5f} {math.sqrt(step/n):.5f} {wrong:4} {peak:3}", end="  ")
        return pos, step, wrong, peak

    print("kind window [base / candidate: n pos_RMSE step_RMSE wrong peak_sq]")
    for label in (*TURNS, *CONTROLS, 0, 1, 3):
        for window in (3, 12):
            keys = [k for k in a if k[3] == window and
                    (k[0] == label or (k[0] in TURNS and k[2] == label))]
            print(label, window, end="  ")
            old, new = reduce_rows(a, keys), reduce_rows(b, keys)
            print()
            assert all(y <= x for x, y in zip(old, new)), (label, window, old, new)
            if label in TURNS:
                assert new[0] < old[0] and new[1] < old[1], (label, window)
    print("PASS paired corners and unchanged controls",
          sum(r["n"] for k, r in a.items() if k[3] == 12)//12, "paths/build")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=TEST.parents[1])
    ap.add_argument("--base-header", type=Path,
                    help="reference solver (default: disable only corner compensation)")
    ap.add_argument("--header", type=Path)
    ap.add_argument("--drag-patch", type=Path, help="stage a replacement drag patch for the candidate only")
    ap.add_argument("--build-dir", type=Path)
    ap.add_argument("--sanitize", action="store_true")
    args = ap.parse_args()
    if not __debug__:
        ap.error("assertions required")
    root = args.root.resolve()
    sys.path[:0] = [str(root / "tools/_lib"), str(root / "tests")]
    import native_touch
    from himax_edge_adjust import cached
    native_touch.X = (args.build_dir or root / ".build").resolve()
    with tempfile.TemporaryDirectory(prefix="hx-corners-") as tmp:
        work = Path(tmp)
        with patch.object(native_touch, "pinned", cached):
            native_touch.himax_tracker(work)
        assert not (work / "HimaxDrag.h").exists()
        baseline = args.base_header
        if baseline is None:
            header = (args.header or root / HEADER).read_bytes()
            marker = b"*corner = gk_drag_corner(p);"
            if header.count(marker) != 1:
                raise ValueError("expected the corner compensation switch or --base-header")
            baseline = work / "no-corner.h"
            baseline.write_bytes(header.replace(marker, b"*corner = false && gk_drag_corner(p);"))
        a, before = run(root, work, "base", baseline, args.sanitize)
        if args.drag_patch:
            original = root / "board/gaokun3/patches/himax-drag.patch"
            subprocess.run(["git", "apply", "--no-index", "--reverse", original], cwd=work, check=True)
            subprocess.run(["git", "apply", "--no-index", args.drag_patch.resolve()], cwd=work, check=True)
        b, current = run(root, work, "candidate", args.header or root / HEADER, args.sanitize)
        compare(a, b)
        check_trim(before, current)


if __name__ == "__main__":
    main()
