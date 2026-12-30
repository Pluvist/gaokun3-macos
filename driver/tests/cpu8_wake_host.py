#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host-only CPU8 admission, idle cadence and short EPSS wake regressions."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

from perf_loop_host import NATIVE, build_fixture


def run(args):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        build_fixture(work)
        # Only the two portable bounded loops. Never execute SMC or ARM assembly.
        src = (NATIVE / "GaokunCpu8.inc").read_text(encoding="utf-8")
        start = src.index("static int\ngk8_wait_ack(void)")
        end = src.index("static void\ngk8_check(", start)
        (work / "cpu8_wait.inc").write_text(src[start:end], encoding="utf-8")
        patch = NATIVE.parent / "patches/xnu/daemon-ecore-pinning.patch"
        added = "\n".join(line[1:] for line in patch.read_text(encoding="utf-8").splitlines()
                          if line.startswith("+") and not line.startswith("+++"))
        start = added.index("static bool\nsched_daemon_ecore_stays(")
        end = added.index("\n}", start) + 2
        (work / "daemon_stays.inc").write_text(added[start:end], encoding="utf-8")
        exe = work / ("cpu8_wake.exe" if os.name == "nt" else "cpu8_wake")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O1", "-DGK3_MAIN=1", "-Wall", "-Wextra",
                        *flags, "-I", work, "-I", NATIVE, work / "perf.cpp",
                        Path(__file__).with_suffix(".cpp"), "-o", exe], check=True)
        cases = ["admission", "edge", "idle7", "idle8", "blank", "join", "pre-arm", "registered",
                 "last-ms", "expired", "input", "input7", "heavy", "pre-heavy", "light",
                 "idle-join", "heavy-fresh", "heavy-expired", "pair-expired", "both-expired"]
        if args.require_peak:
            cases.extend(["heavy-light", "pre-heavy-light", "pair-fresh", "target-light",
                          "over-target-light", "fast-over", "target-remains", "gpu-yield",
                          "hot-pair", "consume-once"])
        failed = []
        for case in cases:
            if subprocess.run([exe, case], timeout=10).returncode:
                failed.append(case)
        if failed:
            raise SystemExit("Failed scenarios: " + ", ".join(failed))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--require-peak", action="store_true",
                        help="also require the heavy-frame vote to survive a newer light frame")
    run(parser.parse_args())
