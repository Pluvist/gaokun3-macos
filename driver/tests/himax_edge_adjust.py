#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline comparison of long edge drags and small deliberate lateral moves."""
import argparse
from collections import Counter, defaultdict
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


def reference_arguments(parser):
    base = parser.add_mutually_exclusive_group()
    base.add_argument("--base", help="Git commit instead of the frozen reference")
    base.add_argument("--base-header", type=Path, help="local snapshot instead of the frozen reference")


def reference(root, args):
    if args.base_header:
        return args.base_header.read_bytes()
    if args.base:
        rev = subprocess.check_output(["git", "rev-parse", "--verify", "--end-of-options",
                                       args.base + "^{commit}"], cwd=root, text=True).strip()
        print("base commit", rev)
        return subprocess.check_output(["git", "show", f"{rev}:{HEADER}"], cwd=root)
    # A source export used on a second machine need not contain the original
    # Git object. This is the exact header at 62d85de8a2703a77c0ad6182601f56d403bea7e0.
    data = (root / "tests/fixtures/himax/drag_62d85de.h").read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(data).hexdigest() != "4717e97eac04f291018c38b41d46541b2b14a43ca9f63dd0721dffc125388f2a":
        raise ValueError("changed reference HX header")
    return data


def cached(directory, base, name, digest):
    data = (directory / name).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"changed HX pin {name}")
    return data.decode()


def execute(root, work, label, header, sanitize, hid):
    # The generated tracker includes HimaxDrag.h by name. Give each variant
    # its own include directory and use the same patched HX source in all runs.
    variant = work / label
    variant.mkdir()
    (variant / "HimaxDrag.h").write_bytes(header)
    himax = (root / HEADER).parent
    exe = variant / "adjust.exe"

    def run(flags):
        options = ["-DGK3_MAIN=1", "-Wall", "-Wextra", "-Werror", *flags,
                   "-I", variant, "-I", work, "-I", himax, "-I", root / "tests"]
        cc = [os.environ.get("CC", "clang"), "-std=gnu11", *options]
        sources = [TEST.with_suffix(".c"), himax / "HimaxFrame.c", work / "hx-algo.c"]
        if hid:
            objects = []
            for source in sources:
                obj = variant / (source.stem + ".o")
                subprocess.run([*cc, "-DHX_ADJUST_HID=1", "-c", source, "-o", obj],
                               cwd=work, check=True)
                objects.append(obj)
            cmd = [os.environ.get("CXX", "clang++"), "-std=c++17", *options,
                   "-I", himax.parent, "-DGK3_NATIVE_TOUCH=1", "-fno-rtti", "-fno-exceptions",
                   TEST.with_suffix(".cpp"), *objects]
        else:
            cmd = [*cc, *sources]
        subprocess.run([*cmd, "-o", exe], cwd=work, check=True)
        return subprocess.check_output([exe], cwd=work, timeout=60)

    result = run(["-O2"])
    if sanitize:
        checked = run(["-O1", "-fsanitize=undefined", "-fsanitize-trap=undefined"])
        if checked != result:
            raise RuntimeError(f"{label} optimized and UBSan results differ")
    print(label, "header sha256", hashlib.sha256(header).hexdigest())
    return result.decode().splitlines()


def unpack(line):
    kind, values = line.split(",", 1)
    nums = tuple(map(int, values.split(",")))
    assert len(nums) == 7 + 3 * 16
    return (kind, *nums[:5]), nums[5:7], nums[7::3], nums[8::3], nums[9::3]


def release_rows(lines, normal):
    # Replaying a shorter prefix must produce the very same X as the long
    # full-frame run. Check that value again after a held frame and HID UP.
    raw = {}
    for line in normal:
        if line.startswith("raw,"):
            (_, hz, o, speed, px, width), pre, ticks, x, _ = unpack(line)
            assert hz == 120 and speed == 2 and ticks == tuple(range(1, 17))
            raw[1-2*o, px, width] = pre[0], x
    assert len(raw) == 36
    reports = {}
    for line in lines:
        sign, px, width, back, pre, up = map(int, line.split(",")[1:])
        k = (sign, px, width, back)
        assert k not in reports and 1 <= back <= 6
        initial, x = raw[sign, px, width]
        assert (pre, up) == (initial, x[back-1]), k
        reports[k] = pre, up
    assert set(reports) == set(product((-1, 1), range(1, 4), range(1, 7), range(1, 7)))
    return reports


def compare_release(old, new, label):
    visible, lost, gained, worse = [], [], [], []
    for k, (pre, up) in old.items():
        now, final = new[k]
        if final > up:
            worse.append(k)
        if pre == k[1] and now != pre:
            raise AssertionError(f"missing pre-return excursion {label} {k}")
        if pre == now == k[1]:
            visible.append(k)
            if up == 0 and final != 0:
                lost.append(k)
            if up != 0 and final == 0:
                gained.append(k)
    print(f"HID {label} -> current: n={len(old)} worse={len(worse)} visible={len(visible)} "
          f"lost={len(lost)} gained={len(gained)}")
    for k in lost:
        print("HID missed return (sign, px, width, back)", k, "UP dx", old[k][1], new[k][1])
    return set(lost)


def expected_paths():
    for sign_index, px, width in product(range(2), range(1, 4), range(1, 7)):
        yield "raw", 120, sign_index, 2, px, width
    for hz, o, speed in product((0, 60, 120), range(8), range(1, 17)):
        yield "stop", hz, o, speed, 0, 0
        for px in range(1, 4):
            yield "step", hz, o, speed, px, 0
            for width in range(1, 7):
                yield "return", hz, o, speed, px, width
        for kind, after in product(("reverse", "corner"), range(1, 17)):
            yield kind, hz, o, speed, after, 0


def compare(base, current, label):
    groups = defaultdict(Counter)
    examples = {}
    missing = set(expected_paths())
    clocks = {120: tuple(range(1, 17)), 60: tuple(range(2, 33, 2)),
              0: (1, 2, 3, 4, 6, 8, 9, 10, 11, 12, 14, 16, 17, 18, 19, 20)}
    for left, right in zip(base, current, strict=True):
        k, prev, ticks, x, y = unpack(left)
        other, now, clock, u, v = unpack(right)
        kind, hz, _, _, after, _ = k
        assert k == other and k in missing and ticks == clock == clocks[hz], k
        missing.remove(k)
        micro = kind in ("step", "return", "raw")
        g = kind + str(after) if micro else kind
        c = groups[g]
        c["paths"] += 1
        # Compare lateral error alone on adjustments and both axes on turns.
        old = [abs(i) for i in x] if micro else [i*i+j*j for i, j in zip(x, y)]
        new = [abs(i) for i in u] if micro else [i*i+j*j for i, j in zip(u, v)]
        c["worse"] += sum(new) > sum(old)
        c["better"] += sum(new) < sum(old)
        c["old"] += sum(old)
        c["new"] += sum(new)
        c["peak_old"] = max(c["peak_old"], max(old))
        c["peak_new"] = max(c["peak_new"], max(new))
        c["higher"] += sum(b > a for a, b in zip(old, new))
        c["lower"] += sum(b < a for a, b in zip(old, new))
        if kind in ("stop", "reverse"):
            assert prev[0] == now[0] == 0 and not any(x) and not any(u)
        if micro:
            assert all(0 <= i <= after for i in (prev[0], now[0]))
            for err in (x, u):
                assert all(0 <= (i + after if kind == "step" else i) <= after for i in err)
        if label == "without damping" and kind not in ("return", "raw"):
            assert left == right, k
        # Never hide a newly lost excursion by shrinking the visible cohort.
        visible = kind in ("return", "raw") and prev[0] == after
        if visible:
            assert now[0] == after, ("missing pre-return excursion", k)
            assert 0 in x and 0 in u
            assert not any(x[x.index(0):]) and not any(u[u.index(0):])
            lag = ticks[u.index(0)] - ticks[x.index(0)]
            c["visible"] += 1
            c["later"] += lag > 0
            c["earlier"] += lag < 0
            c["lag"] = max(c["lag"], lag)
            c["scans"] = max(c["scans"], u.index(0)-x.index(0))
        else:
            lag = 0
        rank = (lag, sum(new)-sum(old), max(new)-max(old))
        if sum(new) > sum(old) and (g not in examples or rank > examples[g][0]):
            examples[g] = (rank, k, ticks, prev, now, x, u, y, v)
    assert not missing, ("missing paths", len(missing))
    print(f"\n{label} -> current, 16 scans/path, lateral absolute px or edge squared px")
    print("group paths worse better old_sum new_sum old_peak new_peak higher lower "
          "visible later earlier max_lag_ticks max_lag_scans")
    for g, c in sorted(groups.items()):
        print(g, *(c[f] for f in ("paths", "worse", "better", "old", "new", "peak_old",
                                  "peak_new", "higher", "lower", "visible", "later", "earlier",
                                  "lag", "scans")))
    for g, (rank, key, ticks, prev, now, x, u, y, v) in sorted(examples.items()):
        print("example", key, "lag_ticks", rank[0], "pre", prev, now,
              "first_6_ticks", ticks[:6], "dx", x[:6], u[:6], "dy", y[:6], v[:6])
    return sum(c["later"] for c in groups.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=TEST.parents[1])
    reference_arguments(parser)
    parser.add_argument("--header", type=Path, help="optional worktree header snapshot")
    parser.add_argument("--build-dir", type=Path, help="cached linux/himax parent")
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--hid", action="store_true", help="also deliver through cached PianoTouch")
    parser.add_argument("--check-release", action="store_true",
                        help="enable HID and fail if a visible return no longer reaches UP")
    parser.add_argument("--no-isolation", action="store_true",
                        help="compare two headers without requiring the 7/8 branch")
    parser.add_argument("--check-return", action="store_true",
                        help="fail on any delayed return after both reports reached the excursion")
    parser.add_argument("--save", type=Path, help="save unabridged CSV data for each variant")
    args = parser.parse_args()
    if not __debug__:
        parser.error("assertions required")
    root = args.root.resolve()
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(root / "tools/_lib"))
    import native_touch
    native_touch.X = (args.build_dir or root / ".build").resolve()
    head = reference(root, args)
    current = (args.header or root / HEADER).read_bytes()
    # A diagnostic third run removes only the 7/8 step in a temporary copy.
    statement = b"return old + DIV_ROUND_CLOSEST(7 * (filtered - old), 8);"
    variants = {"base": head, "current": current}
    if not args.no_isolation and statement in current:
        if current.count(statement) != 1:
            raise RuntimeError("unexpected repeated lateral damping step")
        variants["control"] = current.replace(statement, b"return filtered;")
    hid = args.hid or args.check_release
    results, reports = {}, {}
    with tempfile.TemporaryDirectory(prefix="hx-adjust-") as tmp:
        work = Path(tmp)
        with patch.object(native_touch, "pinned", cached):
            native_touch.himax_tracker(work)
            if hid:
                native_touch.digitizer(work)
        assert not (work / "HimaxDrag.h").exists()
        for label, data in variants.items():
            output = execute(root, work, label, data, args.sanitize, hid)
            releases = [line for line in output if line.startswith("release,")]
            rows = [line for line in output if not line.startswith("release,")]
            assert bool(releases) == hid
            if hid:
                reports[label] = release_rows(releases, rows)
            results[label] = rows
            if args.save:
                args.save.mkdir(parents=True, exist_ok=True)
                names = "kind,hz,orientation,speed2,after,width,pre_x,pre_dy"
                names += "".join(f",tick{i},dx{i},dy{i}" for i in range(1, 17))
                (args.save / (label + ".csv")).write_text(
                    "\n".join([names, *rows, ""]), encoding="utf8")
                if hid:
                    fields = "kind,sign,px,width,back,pre_x,up_dx"
                    (args.save / (label + "_release.csv")).write_text(
                        "\n".join([fields, *releases, ""]), encoding="utf8")
    delayed = compare(results["base"], results["current"], "base")
    if "control" in variants:
        compare(results["control"], results["current"], "without damping")
    if hid:
        lost = compare_release(reports["base"], reports["current"], "base")
        if "control" in variants:
            damped = compare_release(reports["control"], reports["current"], "without damping")
            print("HID lost returns restored without damping", len(lost & damped))
    print("PASS paired replay and invariants", "+ UBSan" if args.sanitize else "")
    failures = []
    if args.check_return and delayed:
        failures.append(f"FAIL {delayed} visible returns later than base (edge and raw combined)")
    if args.check_release and lost:
        failures.append(f"FAIL {len(lost)} visible returns no longer reach the target before HID UP")
    if failures:
        raise SystemExit("\n".join(failures))


if __name__ == "__main__":
    main()
