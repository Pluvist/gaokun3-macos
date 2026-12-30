#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Replay real tracker and palm handling using the cached, pinned HX algorithm."""
import argparse
import csv
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import native_touch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=native_touch.X)
    parser.add_argument("--stress", action="store_true", help="also sweep other speeds and turn phases")
    args = parser.parse_args()
    native_touch.X = args.build_dir.resolve()
    for name in ("hx-algo.c", "hx-algo.h"):
        path = native_touch.X / "linux/himax" / name
        if not path.is_file():
            parser.error(f"missing {path} from the native touch build")
    himax = ROOT / "board/gaokun3/native/Himax"
    with tempfile.TemporaryDirectory() as folder:
        work = Path(folder)
        native_touch.himax_tracker(work)
        for test in ("tpalm_host", "himax_hold", "himax_turn", "himax_motion", "himax_desktop_gap"):
            run_trace(work, himax, test)
        run_drag(work, himax)
        run_gap(work, himax, args.stress)
        run_master(work, himax)
        run_master(work, himax, optimized=True)


def run_drag(work, himax):
    # Same pinned source, compiler, seeds, cadence and noise. Reverse only
    # the drag patch, never the contact/ID, palm or gap fixes.
    before = work / "before-drag"
    before.mkdir()
    for name in ("hx-algo.c", "hx-algo.h"):
        shutil.copyfile(work / name, before / name)
    patch = himax.parents[1] / "patches/himax-drag.patch"
    subprocess.run(["git", "apply", "--no-index", "--reverse", patch], cwd=before, check=True)

    def replay(src):
        exe = src / "drag.exe"
        subprocess.run(["clang", "-std=gnu11", "-DGK3_MAIN=1", "-O1", "-g", "-Wall", "-Wextra",
                        "-Werror", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", src, "-I", himax, ROOT / "tests/himax_drag.c", himax / "HimaxFrame.c",
                        src / "hx-algo.c", "-o", exe, "-lm"], check=True)
        lines = subprocess.check_output([exe], text=True, timeout=120).splitlines()
        row, = csv.DictReader(lines)
        return {k: float(v) for k, v in row.items()}

    base, candidate = replay(before), replay(work)
    assert base["n"] == candidate["n"] == 131072
    assert base["first"] == 21 and candidate["first"] == 10
    assert base["fine"] == 21 and candidate["fine"] == 10
    assert candidate["resume_miss"] == 0, (base, candidate)
    assert candidate["hold"] <= base["hold"] + .001, (base, candidate)
    for field, limit in (("stalls", .75), ("reverse", .85), ("step", .85),
                         ("position", .95), ("cross", 1.0),
                         ("slow_lag", .5), ("slow_pos", .7), ("slow_step", 1.0),
                         ("turn_lag", 1.0), ("turn_pos", 1.0), ("turn_step", 1.0),
                         ("back_reverse", .25), ("back_lag", 1.0), ("back_pos", 1.0),
                         ("back_step", 1.0)):
        assert 0 <= candidate[field] <= limit * base[field], (field, base, candidate)
    print("PASS drag replay", base, "->", candidate, flush=True)


def run_gap(work, himax, stress):
    # Compare against the complete production solver minus just this fix.
    # Apply only inside a fresh temporary directory, never to the cached pin.
    before = work / "before"
    before.mkdir()
    for name in ("hx-algo.c", "hx-algo.h"):
        shutil.copyfile(work / name, before / name)
    patch = himax.parents[1] / "patches/himax-gap.patch"
    subprocess.run(["git", "apply", "--no-index", "--reverse", patch], cwd=before, check=True)

    def replay(src, sanitize=False):
        exe = src / ("gap-san.exe" if sanitize else "gap.exe")
        flags = (["-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
                 if sanitize else ["-O2"])
        subprocess.run(["clang", "-std=gnu11", "-DGK3_MAIN=1", f"-DGK_GAP_BASE={int(src == before)}",
                        "-Wall", "-Wextra", "-Werror", *flags, "-I", src, "-I", himax,
                        ROOT / "tests/himax_gap.c", himax / "HimaxFrame.c", src / "hx-algo.c",
                        "-o", exe], check=True)
        outputs = []
        for args in ([[], ["--stress"]] if stress else [[]]):
            data = subprocess.check_output([exe, *args], text=True, timeout=120)
            outputs.append([{k: int(v) for k, v in r.items()} for r in csv.DictReader(data.splitlines())])
        return outputs

    base, candidate = replay(before), replay(work)
    assert candidate == replay(work, sanitize=True)
    for i, (original, fixed) in enumerate(zip(base, candidate)):
        assert len(original) == len(fixed) == (12440 if i else 3840)
        identity = (("key", "mode", "k", "rate", "dir", "change", "gap", "cx", "cy") if i
                        else ("key", "mode", "rate", "sx", "sy", "end", "gap", "span_ns"))
        for a, b in zip(original, fixed):
            assert all(a[k] == b[k] for k in identity)
            if not a["gap"]:
                assert a == b, (a, b)
            else:
                for k in ("downs", "stale", "extra", "absent"):
                    assert b[k] <= a[k], (k, a, b)
                if not i:
                    assert b["stale_ns"] <= a["stale_ns"]
                    if a["mode"] != 4:
                        assert (b["downs"], b["stale"], b["absent"]) == (1, 0, 0), b
        clean = sum(not x["gap"] for x in fixed)
        assert clean == (0 if i else 1920)

        def totals(rows):
            group = [x for x in rows if x["gap"]]
            return (sum(x["downs"] > 1 for x in group), sum(x["stale"] for x in group),
                    sum(x["extra"] for x in group), sum(x["absent"] for x in group))

        old, new = totals(original), totals(fixed)
        limits = (2389, 11292, 1053, 450) if i else (64, 320, 0, 4)
        assert all(x <= y for x, y in zip(new, limits)), new
        assert new[0] < old[0] and new[1] < old[1], (old, new)
        print("PASS gap", len(fixed) - clean, "unchanged controls", clean,
              "extra DOWN traces, stale/extra/empty frames", old, "->", new)


def run_master(work, himax, *, optimized=False):
    # Only C needs GK3_MAIN. The host GENI C++ header uses stdio without it.
    mode = (["-O2", "-DNDEBUG"] if optimized else
            ["-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"])
    flags = [*mode, "-I", work, "-I", himax, "-I", himax.parent]
    strict = ["-Wall", "-Wextra", "-Werror"]
    objs = []
    for src in (work / "hx-algo.c", himax / "HimaxFrame.c", ROOT / "tests/pen_master_oracle.c"):
        obj = work / (src.stem + ".o")
        subprocess.run(["clang", "-std=gnu11", "-DGK3_MAIN=1", *flags, *(strict if src.parent != work else []),
                        "-c", src, "-o", obj], check=True)
        objs.append(obj)
    exe = work / "pen_master.exe"
    subprocess.run(["clang++", "-std=c++17", "-fno-rtti", "-fno-exceptions", *flags, *strict,
                    "-DPEN_CHAIN_FIFO", ROOT / "tests/pstream_host.cpp",
                    ROOT / "tests/pen_master_host.cpp", *objs, "-o", exe], check=True)
    subprocess.run([exe], check=True, timeout=60)


def run_trace(work, himax, test):
    exe = work / (test + ".exe")
    flags = ["-DGK3_MAIN=1"] if test == "himax_desktop_gap" else []
    subprocess.run(["clang", "-std=gnu11", *flags, "-O1", "-g", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-I", himax, "-I", work,
                    ROOT / "tests" / (test + ".c"), himax / "HimaxFrame.c", work / "hx-algo.c",
                    "-o", exe, "-lm"], check=True)
    if test != "himax_motion":
        subprocess.run([exe], check=True)
        return
    output = subprocess.check_output([exe], text=True)
    rows = list(csv.DictReader(output.splitlines()))
    # Error limits use tracker coordinates in deterministic synthetic
    # sweeps. These are not physical accuracy or input latency numbers.
    for name, count, position, step in (
        ("hold", 327680, .84, .68), ("drag", 1310720, 1.88, 1.04),
        ("turn", 122880, 4.6, 9.1), ("zigzag", 983040, 5.0, 4.0),
        ("stop", 4096, 1.26, 1.57), ("corner", 1536, 5.0, 4.1),
    ):
        group = [r for r in rows if r["track"] == name]
        assert sum(int(r["n"]) for r in group) == count
        for metric, limit in (("rmse", position), ("step_rmse", step)):
            rms = math.sqrt(sum(int(r["n"]) * float(r[metric])**2 for r in group) / count)
            assert rms < limit, (name, metric, rms, limit)
        print("PASS", name, count)


if __name__ == "__main__":
    main()
