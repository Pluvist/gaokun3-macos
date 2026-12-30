#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay visibility edges and counter wraps in the EPSS worker."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

from perf_loop_host import NATIVE, build_fixture


# Each case starts from idle G0. Expect the first sampled frame cost, tail,
# and remaining foreground hold in ms. 'none' also covers a direct sample.
CASES = {
    "wrap-peak": (15000, "sub", 500), "wrap-target": (15000, "target", 500),
    "after-zero": (7200, "sub", 500), "wrap-expire": (6000, "sub", 0),
    "clock-before": (15000, "sub", 500), "clock-wrap": (15000, "sub", 500),
    "fresh-edge": (15000, "sub", 500), "stale-edge": (1000, "none", 0),
    "cycle": (1000, "none", 0), "cycle-target": (6000, "sub", 0),
    "cycle-fresh": (7200, "sub", 500), "cycle-only": (0, "none", 0),
    "off-last": (0, "none", 0), "off-middle": (1000, "none", 0),
    "late-old": (1000, "none", 0), "in-flight": (0, "none", 0),
    "after-read": (0, "none", 0), "repeat-on": (15000, "sub", 500),
    "two-cycles": (1000, "none", 0), "observed": (0, "none", 600),
    "cadence": (7200, "none", 0), "prearm": (0, "none", 0),
    "live-cycle": (15000, "sub", 500),
    "unblank-zero": (15000, "sub", 500), "unblank-max": (15000, "sub", 500),
    "prearm-fresh": (15000, "sub", 500),
    "short-after-cycle": (0, "none", 0), "short-three": (0, "none", 500),
    "legacy-old": (0, "none", 0), "legacy-fresh": (0, "none", 500),
    "legacy-mixed": (0, "none", 0),
}

VISIBLE_DELTA = {
    "cycle": 2, "cycle-target": 3, "cycle-fresh": 3, "cycle-only": 0,
    "off-last": 0, "off-middle": 1, "late-old": 1, "in-flight": 0,
    "after-read": 0, "two-cycles": 1, "observed": 0, "cadence": 1,
    "prearm": 0, "prearm-fresh": 2, "unblank-zero": 2, "unblank-max": 2,
    "short-after-cycle": 1, "short-three": 3, "legacy-old": 0, "legacy-fresh": 3,
    "legacy-mixed": 2,
}

# Two consecutive samples (delta, cost, sub-target tail, hold, applied gear).
# The next idle poll must see no replay. "peak" varies with cluster mode.
IDLE = (0, 0, 0, 0, 0)
LIGHT = (2, 1000, 0, 0, 1)
INTERLEAVINGS = {
    "race-window": (IDLE, LIGHT),  # two old validations and one new
    "race-rebase": (IDLE, LIGHT),  # old timing, newer unblank baseline
    "race-base": (IDLE, LIGHT),    # new validations after reading baseline
    # Immediate recheck after G1 still observes G0 in the mock, so LMH caps P.
    "race-frame": ((2, 0, 0, 0, 1), (2, 15000, 1, 500, 4)),
    "race-swaps": (IDLE, (4, 15000, 1, 500, "peak")),
    "race-same": ((5, 15000, 1, 500, "peak"), (1, 1000, 0, 472, "peak")),
    "race-late": (IDLE, (4, 15000, 1, 500, "peak")),
    # Both counters wrap at the new peak. A reset suppresses only legacy delta.
    "race-edge": (IDLE, (2, 15000, 1, 500, "peak")),
    "race-expired": (IDLE, IDLE),
}


def instrument(source):
    # No policy calculations in the probes. Insert only at unique anchors.
    clock = "const uint64_t now=mach_absolute_time();\n        const uint64_t tMs="
    step = "const gkepss::Decision dec=gov.step(sample);"
    if source.count(clock) != 1 or source.count(step) != 1:
        raise ValueError("EPSS worker changed, review probe locations")
    declarations = """
extern "C" void afterClock();
extern "C" void afterRead(const char *);
extern "C" void observe(const gkepss::Sample &, const gkepss::Governor &);
"""
    source = source.replace("namespace {", declarations + "\nnamespace {", 1)
    source = source.replace(clock, clock.replace(";\n", "; afterClock();\n"))
    source = source.replace(step, step + "\n        observe(sample, gov);")
    baseline = "prevSwaps=load(unblankSwaps);"
    for anchor, cases in (
        ("const uint64_t rawFrameSeq=readFrame(frame,prevRawFrames);", ("frame",)),
        ("const bool panelOff=window==kPanelOff;", ("window", "rebase", "same")),
        (baseline, ("base", "late", "edge", "expired")),
        ("const uint32_t swaps=load(native_legacy_swap_accepted_count);", ("swaps",)),
    ):
        if source.count(anchor) != 1:
            raise ValueError(f"EPSS worker changed, review probe at {anchor}")
        probe = anchor + "".join(f'\n        afterRead("race-{case}");' for case in cases)
        # The baseline load is conditional. Keep its probes inside that branch.
        source = source.replace(anchor, "{ " + probe + " }" if anchor == baseline else probe)
    return source + """
extern "C" void seedCount(uint64_t n) { store(frameCount,n); }
extern "C" uint64_t publishedCount() { return load(frameCount); }
"""


def run(args):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        source = (args.native / "GaokunPerf.cpp").read_text(encoding="utf-8")
        build_fixture(work, perf=instrument(source))
        exe = work / ("window.exe" if os.name == "nt" else "window")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O1", "-DGK3_MAIN=1", "-Wall", "-Wextra",
                        *flags, "-I", work, "-I", args.native, "-I", NATIVE, work / "perf.cpp",
                        Path(__file__).with_suffix(".cpp"), "-o", exe], check=True)
        errors = []
        for case, (cost, tail, hold) in CASES.items():
            for mode in ("coupled", "split"):
                trace = subprocess.check_output([exe, case, mode], text=True, timeout=8).strip()
                row = dict(item.split("=") for item in trace.split())
                gear = (5 if mode == "split" else 4) if hold == 500 else (
                    4 if hold else 3 if cost == 6000 else 1 if cost else 0)
                if case in ("short-three", "legacy-fresh"):
                    gear = 4  # Unmeasured stream bootstrap, even with split clusters.
                if case in ("short-after-cycle", "legacy-mixed"):
                    gear = 1
                wakes = 0 if case in ("prearm", "prearm-fresh", "clock-before") else (
                    2 if case == "observed" else 1)
                expected = (cost, tail, hold, gear, VISIBLE_DELTA.get(case), wakes)
                actual = (int(row["cost"]), row["tail"], int(row["hold"]), int(row["gear"]),
                          int(row["delta"]) if case in VISIBLE_DELTA else None, int(row["wakes"]))
                if (actual != expected or int(row["renew"]) or int(row["final"]) != 1
                        or int(row["waitError"])):
                    errors.append((case, mode))
                    print("FAIL", case, mode, trace, "expected", expected, flush=True)
                else:
                    print("PASS", case, mode, trace, flush=True)
        for case, samples in INTERLEAVINGS.items():
            for mode in ("coupled", "split"):
                peak = 5 if mode == "split" else 4
                expected = {f"{key}{i}": peak if v == "peak" else v
                            for i, sample in enumerate(samples, 1)
                            for key, v in zip(("delta", "cost", "sub", "hold", "gear"), sample)}
                immediate = case in ("race-frame", "race-swaps", "race-late", "race-edge")
                expected.update(replay=0, renew=0, waited=int(not immediate))
                trace = subprocess.check_output([exe, case, mode], text=True, timeout=8).strip()
                actual = {k: int(v) for k, v in (item.split("=") for item in trace.split())}
                if actual != expected:
                    errors.append((case, mode))
                    print("FAIL", case, mode, trace, "expected", expected, flush=True)
                else:
                    print("PASS", case, mode, trace, flush=True)
        if errors:
            raise SystemExit(f"Failed {len(errors)}/{2 * (len(CASES) + len(INTERLEAVINGS))} schedules")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--native", type=Path, default=NATIVE)
    parser.add_argument("--sanitize", action="store_true")
    run(parser.parse_args())
