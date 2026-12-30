#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""EPSS event schedules and publication checks. Run with --sanitize [--compare]."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

from perf_loop_host import build_fixture, NATIVE, ROOT


def run(work, args, baseline=False):
    label = "bb4eecf" if baseline else "current"
    work = work / label
    work.mkdir()
    source = None
    if baseline:
        def original(name):
            path = (NATIVE / name).relative_to(ROOT).as_posix()
            return subprocess.check_output(["git", "show", f"bb4eecf:{path}"], cwd=ROOT)
        source = original("GaokunPerf.cpp").decode()
        for header in ("GaokunBootArgs.h", "GaokunCpu8.h", "GaokunEpss.h", "GaokunEpssPolicy.h",
                       "GaokunTouchStats.h", "GaokunProfile.def"):
            (work / header).write_bytes(original(header))
    build_fixture(work, perf=source)
    exe = work / ("ecowake.exe" if os.name == "nt" else "ecowake")
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
    subprocess.run([args.cxx, "-std=c++17", "-O1", "-DGK3_MAIN=1", "-Wall", "-Wextra", "-pthread",
                    *flags, "-I", work, "-I", NATIVE, work / "perf.cpp",
                    ROOT / "tests/ecowake_host.cpp", "-o", exe], check=True)
    for case in ("touch240", "touch1000", "blank", "release", "hot", "arming", "snapshot",
                 "interactive", "middle", "wrap32", "wrap64", "frame-wrap"):
        subprocess.run([exe, label, case], check=True, timeout=15)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--compare", action="store_true", help="also measure bb4eecf using git show")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        if args.compare:
            run(Path(tmp), args, True)
        run(Path(tmp), args)
