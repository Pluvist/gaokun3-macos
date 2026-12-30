#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline paired short-pause replay against pinned HX, using only cached inputs."""
import argparse
import csv
import hashlib
from itertools import product
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

TEST = Path(__file__).resolve()
HEADER = "board/gaokun3/native/Himax/HimaxDrag.h"


def run(root, src, label, data, sanitize, hid):
    variant = src / label
    variant.mkdir()
    print(label, "header sha256", hashlib.sha256(data).hexdigest(), flush=True)
    (variant / "HimaxDrag.h").write_bytes(data)
    himax = (root / HEADER).parent

    def compile_run(flags):
        common = ["-DGK3_MAIN=1", "-Wall", "-Wextra", "-Werror", *flags,
                  "-I", variant, "-I", src, "-I", himax, "-I", root / "tests"]
        cc = [os.environ.get("CC", "clang"), "-std=gnu11", *common]
        objects = []
        for path in (himax / "HimaxFrame.c", src / "hx-algo.c"):
            obj = variant / (path.stem + ".o")
            subprocess.run([*cc, "-c", path, "-o", obj], cwd=variant, check=True)
            objects.append(obj)
        exe = variant / "pause.exe"
        subprocess.run([*cc, TEST.with_suffix(".c"), *objects, "-o", exe], cwd=variant, check=True)
        motion = subprocess.check_output([exe], cwd=variant, timeout=90, text=True)
        if not hid:
            return motion, None
        raw = TEST.with_name("himax_drag_pause_hid.c")
        obj = variant / "hid.o"
        subprocess.run([*cc, "-c", raw, "-o", obj], cwd=variant, check=True)
        exe = variant / "hid.exe"
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", *common,
                        "-I", himax.parent, "-DGK3_NATIVE_TOUCH=1", "-fno-rtti", "-fno-exceptions",
                        root / "tests/himax_edge_adjust.cpp", obj, *objects, "-o", exe],
                       cwd=variant, check=True)
        return motion, subprocess.check_output([exe], cwd=variant, timeout=180, text=True)

    out = compile_run(["-O2"])
    if sanitize:
        assert compile_run(["-O1", "-fsanitize=undefined", "-fsanitize-trap=undefined"]) == out
    lines = out[0].splitlines()
    masks = {}
    for line in lines[:3]:
        name, data = line.split()
        masks[name] = bytes.fromhex(data)
        assert len(masks[name]) == 4*8*2*4*12*7*6
    assert set(masks) == {"fine0", "fine1", "fine3"}
    rows = list(csv.DictReader(lines[3:]))
    groups = list(product(("0", "1", "3", "impulse"), ("0", "1-3", "4-6"), ("back", "resume")))
    assert [(r["noise"], r["pause"], r["dir"]) for r in rows] == groups
    return masks, rows, out[1]


def check_hid(before, current, output):
    # Independently reconstruct the complete intervention grid and the
    # expected two-axis coordinates, including repeats and early releases.
    expected = product((120, 60, 40), range(-3, 4), range(-3, 4),
                       range(4), range(7), range(1, 7))
    a, b = (csv.DictReader(data.splitlines()) for data in (before, current))
    pairs, lost, gained = [], [], 0
    fine_losses = []
    base_hits = hits = 0
    for key, left, right in zip(expected, a, b, strict=True):
        hz, x, y, o, pause, width = key
        u, v = (-x if o & 1 else x), y
        goal = (v, u) if o & 2 else (u, v)
        for r in (left, right):
            assert tuple(int(r[k]) for k in ("hz", "along", "across", "orientation",
                                              "pause", "width")) == key
            assert (int(r["goal_x"]), int(r["goal_y"])) == goal
        old, new = ((int(r["up_x"]), int(r["up_y"])) for r in (left, right))
        base_hits += old == goal
        hits += new == goal
        if old == goal != new:
            lost.append((key, goal, new))
            if 1 <= x*x + y*y <= 9:
                fine_losses.append((key, goal, new))
        gained += old != goal == new
        if output:
            pairs.append({**right, "base_up_x": old[0], "base_up_y": old[1]})
    if output:
        with output.open("w", newline="", encoding="utf8") as stream:
            writer = csv.DictWriter(stream, list(pairs[0]))
            writer.writeheader()
            writer.writerows(pairs)
    assert base_hits > 0 and hits == base_hits - len(lost) + gained
    print("HID 147 taps, 24696 releases, exact hits", base_hits, "->", hits,
          "lost", len(lost), "gained", gained, "lost within 1-3 px", len(fine_losses))
    if lost:
        print("HID loss (hz, along, across, orientation, pause, width), goal, UP",
              *(fine_losses or lost)[0])
    return len(lost)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=TEST.parents[1])
    from himax_edge_adjust import reference, reference_arguments
    reference_arguments(parser)
    parser.add_argument("--build-dir", type=Path, help="cached linux/himax parent")
    parser.add_argument("--header", type=Path)
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--hid-csv", type=Path, help="also replay full frames and save paired HID releases")
    parser.add_argument("--check-endpoints", action="store_true",
                        help="reject newly missed centroid or full-frame HID targets")
    parser.add_argument("--check-motion", action="store_true",
                        help="reject increases in any motion metric within each matched group")
    args = parser.parse_args()
    if not __debug__:
        parser.error("assertions required")
    root = args.root.resolve()
    sys.path[:0] = [str(root / "tools/_lib"), str(root / "tests")]
    import native_touch
    from himax_edge_adjust import cached
    native_touch.X = (args.build_dir or root / ".build").resolve()
    hid = args.check_endpoints or args.hid_csv is not None
    with tempfile.TemporaryDirectory(prefix="hx-pause-") as folder:
        work = Path(folder)
        with patch.object(native_touch, "pinned", cached):
            native_touch.himax_tracker(work)
            if hid:
                native_touch.digitizer(work)
        assert not (work / "HimaxDrag.h").exists()
        a, old, first = run(root, work, "base", reference(root, args), args.sanitize, hid)
        b, new, second = run(root, work, "current", (args.header or root / HEADER).read_bytes(), args.sanitize, hid)
    fields = list(old[0])[4:]
    assert fields == ["first_wrong", "wrong", "first_idle", "stalls", "lag_ticks", "pos2", "step2", "peak2"]
    failures = []
    print("Noise pause direction deltas", *fields)
    for x, y in zip(old, new, strict=True):
        assert all(x[k] == y[k] for k in list(x)[:4])
        print(x["noise"], x["pause"], x["dir"], *(int(y[k])-int(x[k]) for k in fields))
        if args.check_motion:
            for k in fields:
                if int(y[k]) > int(x[k]):
                    failures.append(f"{x['noise']} {x['pause']} {x['dir']} {k} {x[k]} -> {y[k]}")
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf8") as stream:
            writer = csv.DictWriter(stream, [*new[0], *("base_"+f for f in fields)])
            writer.writeheader()
            for x, y in zip(old, new, strict=True):
                writer.writerow({**y, **{"base_"+f: x[f] for f in fields}})
    lost_total = 0
    for name in a:
        losses = [sum(bool((x & ~y) & (1 << i)) for x, y in zip(a[name], b[name], strict=True))
                  for i in range(8)]
        gained = sum((y & ~x).bit_count() for x, y in zip(a[name], b[name], strict=True))
        print(name, len(a[name]), "traces, lost by release scan", losses, "gained", gained)
        lost_total += sum(losses)
    if args.check_endpoints and lost_total:
        failures.append(f"{lost_total} newly missed fine endpoints")
    if hid:
        lost = check_hid(first, second, args.hid_csv)
        if args.check_endpoints and lost:
            failures.append(f"{lost} newly missed HID endpoints")
    if failures:
        raise SystemExit("FAIL " + "\nFAIL ".join(failures))
    print("PASS paired pause replay", "+ UBSan" if args.sanitize else "")


if __name__ == "__main__":
    main()
