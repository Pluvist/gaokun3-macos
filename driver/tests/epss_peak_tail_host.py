#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the worker's bounded peak and thermal regressions with the upstream XNU stubs."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

from perf_loop_host import NATIVE, build_fixture

CASES = ("mid120", "mid60", "target", "single", "calm", "stop", "prearm", "sweep",
         "hysteresis", "loss", "blank", "lpm", "yield", "peak-target", "recover-hot",
         "recover-loss", "fallback", "renew", "expired-loss", "direct")


def check(case, mode, row):
    peak = 5 if mode == "split" else 4
    expected = {"target": 3, "blank": 0, "loss": 0, "hysteresis": 1,
                "recover-hot": 1, "lpm": 3, "yield": 3}.get(case, peak)
    assert row["first"] == expected, (case, mode, row)
    if case in ("mid120", "mid60", "calm", "target", "recover-hot", "recover-loss", "fallback"):
        assert row["final"] == 1 and 500 <= row["lastAboveLight"] <= 1900, (case, mode, row)
        assert row["highMs"] <= 580 and row["burstMs"] <= 80, (case, mode, row)
    if case == "peak-target":
        # The newer frame alone calls for G3. Bound only the older overrun's excess.
        assert row["final"] == 3 and 500 <= row["highMs"] <= 580, (case, mode, row)
    if case in ("recover-hot", "recover-loss"):
        assert row["highMs"] >= 400, (case, mode, row)
    if case == "lpm":
        assert row["final"] == 3 and row["frames"] == 362, (case, mode, row)
    if case in ("loss", "blank"):
        assert row["frames"] == 146, (case, mode, row)
    if case == "renew":
        assert row["final"] == 1 and row["wakes"] == 1, (case, mode, row)
        assert 3300 <= row["highMs"] <= 3380 and 4500 <= row["lastAboveLight"] <= 4700, (case, mode, row)
    if case == "expired-loss":
        assert row["final"] == 1 and row["highMs"] == 20 and row["wakes"] == 1, (case, mode, row)
    if case == "direct":
        # A later, directly observed overrun must supersede the recovered peak.
        assert row["final"] == 4 and row["highMs"] == 10000, (case, mode, row)
    if case in ("sweep", "hysteresis"):
        assert row["final"] == 5, (case, mode, row)
    if case in ("blank", "loss", "lpm", "sweep", "hysteresis"):
        assert row["wakes"] == 1, (case, mode, row)
    if case == "yield":
        assert row["wakes"] <= 151 and row["final"] == 3, (case, mode, row)


def run(args):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        build_fixture(work)
        exe = work / ("tail.exe" if os.name == "nt" else "tail")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O1", "-DGK3_MAIN=1", "-Wall", "-Wextra",
                        *flags, "-I", work, "-I", NATIVE, work / "perf.cpp",
                        Path(__file__).with_suffix(".cpp"), "-o", exe], check=True)
        for case in CASES:
            for mode in ("coupled", "split"):
                trace = subprocess.check_output([exe, case, mode], text=True, timeout=8).strip()
                row = {k: int(v) for k, v in (s.split("=") for s in trace.split()[2:])}
                check(case, mode, row)
                print("PASS", trace, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    run(parser.parse_args())
