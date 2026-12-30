#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline HX path replay. Run python -B tests/himax_drag_paths.py after caching native touch inputs."""
import argparse
from collections import Counter
import csv
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


TEST = Path(__file__).resolve()
# Replay regression ceilings, not device specifications. Each tuple is
# squared peak error, squared peak on fresh detections, and lag in 120 Hz ticks.
# Columns are 60 Hz, 120 Hz, and alternating 120/60 Hz respectively.
LIMITS = {
    "onset":   [(80, 80, 6), (80, 80, 6), (80, 80, 7)],
    "arc":     [(18, 18, 2), (9, 9, 3), (9, 9, 3)],
    "turn":    [(37, 37, 2), (36, 36, 1), (36, 36, 2)],
    "reverse": [(36, 36, 2), (36, 36, 1), (36, 36, 2)],
    "edge":    [(26, 26, 2), (16, 16, 1), (16, 16, 1)],
    "clean":   [(16, 16, 2), (9, 9, 1), (9, 9, 2)],
    "skip":    [(256, 25, 4), (64, 16, 2), (225, 16, 2)],
    "blank":   [(256, 26, 4), (64, 25, 3), (225, 25, 3)],
}
METRICS = ("peak2", "fresh2", "ticks")
RAW_METRICS = ("first_px", "ticks", "peak_px")


def replay(src, himax, sanitize=False):
    exe = src / ("check.exe" if sanitize else "paths.exe")
    flags = (["-O1", "-fsanitize=undefined", "-fsanitize-trap=undefined"]
             if sanitize else ["-O2"])
    subprocess.run([os.environ.get("CC", "clang"), "-std=gnu11", "-DGK3_MAIN=1",
                    "-Wall", "-Wextra", "-Werror", *flags, "-I", src, "-I", himax,
                    TEST.with_suffix(".c"), himax / "HimaxFrame.c", src / "hx-algo.c",
                    "-o", exe], check=True)

    def run(*args):
        data = subprocess.check_output([exe, *args], text=True, timeout=60)
        return [{k: v if k == "path" else int(v) for k, v in row.items()}
                for row in csv.DictReader(data.splitlines())]

    return run(), run("--raw"), run("--tails")


def percentile(hist, pct):
    # Nearest rank on the entire set of samples, not a mean of per-run P99s.
    rank = (sum(hist.values())*pct + 99)//100
    for error2, n in sorted(hist.items()):
        rank -= n
        if rank <= 0:
            return error2
    raise AssertionError("empty sample set")


def histograms(rows):
    result = {}
    for r in rows:
        k = tuple(r[f] for f in ("path", "hz", "amplitude", "size"))
        hist = result.setdefault(k, Counter())
        assert r["n"] > 0 and 0 <= r["error2"] < 4096 and r["error2"] not in hist
        hist[r["error2"]] = r["n"]
    # The 4-tick turn windows overlap their corresponding return strokes.
    # Mixed cadence starts each return with four 120 Hz scans.
    lengths = {"diagonal": 48, "fast": 8, "slow": 32, "fast_turn": 4, "slow_turn": 4}
    for phase, ticks in lengths.items():
        for hz in (0, 60, 120):
            scans = ticks*hz//120 if hz else (4 if ticks == 4 else ticks*3//4)
            for amp in (0, 1, 3):
                for size in (10, 40):
                    key = (phase, hz, amp, size)
                    assert sum(result[key].values()) == scans*8*16, key
    assert len(result) == 90
    return result


def check_tails(before, current, output):
    base, merged = histograms(before), histograms(current)
    # Per-amplitude squared P99 and maximum error ceilings from 0f38590.
    bounds = {
        "diagonal": [(41, 45), (41, 72), (45, 130)],
        "fast": [(29, 29), (40, 65), (68, 125)],
        "slow": [(25, 25), (25, 65), (34, 80)],
        "fast_turn": [(29, 29), (40, 65), (73, 125)],
        "slow_turn": [(25, 25), (45, 65), (45, 65)],
    }
    rows = []
    for phase in bounds:
        for amps in ((0,), (1,), (3,), (1, 3)):
            a, b = Counter(), Counter()
            for key in base:
                if key[0] == phase and key[2] in amps:
                    a.update(base[key])
                    b.update(merged[key])
            count = sum(a.values())
            assert count == sum(b.values())
            p, q = percentile(a, 99), percentile(b, 99)
            if len(amps) == 1:
                limit, peak = bounds[phase][(0, 1, 3).index(amps[0])]
                assert q <= limit and max(b) <= peak, (phase, amps, q, max(b))
            else:
                print(f"Noise +/-1,3 {phase:10} n={count:5}: P99 {math.sqrt(p):.3f}"
                      f" -> {math.sqrt(q):.3f} px, max {math.sqrt(max(a)):.3f} -> {math.sqrt(max(b)):.3f}")
            rows.append([phase, "+".join(map(str, amps)), count, p, q, max(a), max(b)])
    if output:
        with output.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["path", "amplitudes", "n", "base_p99_sq", "p99_sq", "base_max_sq", "max_sq"])
            writer.writerows(rows)


def check_raw(before, current):
    # Delays from the first displaced centroid, including empty detections.
    # -1 means the original contact stayed anchored or ended before unlocking.
    ticks = {60: (18, 28, 30, 32, -1), 120: (9, 14, 15, 16, -1), 0: (12, 19, 20, 21, -1)}
    expected = {(hz, d, g) for hz in ticks for d in (-1, 1) for g in range(5)}
    assert len(before) == len(current) == len(expected)
    for old, new in zip(before, current):
        hz, gap = new["hz"], new["gap"]
        expected.remove((hz, new["dir"], gap))
        assert all(old[k] == new[k] for k in new if k not in RAW_METRICS), (old, new)
        assert new["frames"] == 22 + gap
        assert old["first_px"] == old["ticks"] == -1 and old["peak_px"] == (9 if gap == 4 else 16)
        assert new["first_px"] == (10, 14, 14, 14, -1)[gap], new
        assert new["ticks"] == ticks[hz][gap] and new["peak_px"] <= (9, 13, 13, 13, 9)[gap], new
    print("PASS raw HX boundary", len(current), "pairs,", sum(r["frames"] for r in current),
          "frames/build; unlock px for 0/1-3/4 blanks: 10/14/restart")


def export(path, before, current, metrics):
    if path:
        with path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, [*current[0], *("base_" + k for k in metrics)])
            writer.writeheader()
            for old, new in zip(before, current, strict=True):
                writer.writerow({**new, **{"base_" + k: old[k] for k in metrics}})


def peaks(rows):
    pos, fresh, ticks = (max(r[key] for r in rows) for key in METRICS)
    return f"{math.sqrt(pos):6.3f} {math.sqrt(fresh):6.3f} {ticks*1000/120:7.3f}"


def check(before, current):
    # Compare the same scans and the same gaps. Never silently drop a difficult
    # crossing or omit a duplicate trace in a dictionary keyed on motion alone.
    assert len(before) == len(current) == 1104
    assert len({tuple(r[k] for k in ("path", "hz", "orientation", "size", "phase", "width"))
                for r in current}) == len(current)
    assert [sum(r[k] for r in current) for k in ("n", "missing", "events")] == [95904, 9216, 8664]
    for old, new in zip(before, current):
        assert all(old[k] == new[k] for k in new if k not in METRICS), (old, new)
        assert new["missing"] == 8*new["width"] and 0 <= new["fresh2"] <= new["peak2"]
        bounds = LIMITS[new["path"]][(60, 120, 0).index(new["hz"])]
        assert all(0 <= new[k] <= v for k, v in zip(METRICS, bounds)), (new, bounds)
        if new["path"] == "onset":
            assert new["ticks"] < old["ticks"] and new["peak2"] < old["peak2"], (old, new)
    print("Maxima: all px, fresh px, lag ms. Onset uses first movement, others leg midpoint.")
    print("path       scans    without drag patch       with drag patch")
    for path in LIMITS:
        old = [r for r in before if r["path"] == path]
        new = [r for r in current if r["path"] == path]
        print(f"{path:8} {sum(r['n'] for r in new):7}   {peaks(old)}   {peaks(new)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=TEST.parents[1], help="source tree if run externally")
    parser.add_argument("--build-dir", type=Path, help="cache containing linux/himax/hx-algo.[ch]")
    parser.add_argument("--csv", type=Path, help="write individual paired trace measurements")
    parser.add_argument("--raw-csv", type=Path, help="write paired full-frame onset and gap measurements")
    parser.add_argument("--tails-csv", type=Path, help="squared-error quantiles by phase and input noise")
    parser.add_argument("--sanitize", action="store_true", help="also compare Clang UBSan trap builds")
    args = parser.parse_args()
    if not __debug__:
        parser.error("run Python without -O so replay assertions are enabled")
    root = args.root.resolve()
    sys.path.insert(0, str(root / "tools/_lib"))
    import native_touch
    native_touch.X = (args.build_dir or root / ".build").resolve()
    for name in ("hx-algo.c", "hx-algo.h"):
        pin = native_touch.X / "linux/himax" / name
        if not pin.is_file():
            parser.error(f"missing pinned file {pin}")
    board = root / "board/gaokun3"
    himax = board / "native/Himax"
    with tempfile.TemporaryDirectory(prefix="hx-paths-") as folder:
        work = Path(folder)
        native_touch.himax_tracker(work)
        base = work / "before-drag"
        base.mkdir()
        for name in ("hx-algo.c", "hx-algo.h"):
            shutil.copyfile(work / name, base / name)
        subprocess.run(["git", "apply", "--no-index", "--reverse", board / "patches/himax-drag.patch"],
                       cwd=base, check=True)
        before, raw_before, old_tails = replay(base, himax)
        current, raw, tails = replay(work, himax)
        if args.sanitize:
            assert (before, raw_before, old_tails) == replay(base, himax, True)
            assert (current, raw, tails) == replay(work, himax, True)
        export(args.csv, before, current, METRICS)
        export(args.raw_csv, raw_before, raw, RAW_METRICS)
        check(before, current)
        check_raw(raw_before, raw)
        check_tails(old_tails, tails, args.tails_csv)
        print("PASS HX drag paths", len(current), "paired traces", "+ UBSan" if args.sanitize else "")


if __name__ == "__main__":
    main()
