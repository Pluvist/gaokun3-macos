#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise IRQ, wait and fence recheck paths. Add --compare for bb4eecf."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
GPU = ROOT / "gpu/native"


def run(args, baseline):
    def source(name):
        if baseline:
            return subprocess.check_output(
                ["git", "show", f"bb4eecf:gpu/native/{name}"], cwd=ROOT, encoding="utf8")
        return (GPU / name).read_text(encoding="utf8")

    with tempfile.TemporaryDirectory() as temp:
        work = Path(temp)
        for name in ("kern/clock.h", "kern/thread.h", "kern/sched_prim.h", "kern/cpu_data.h",
                     "IOKit/IOLib.h", "IOKit/IOLocks.h"):
            (work / name).parent.mkdir(exist_ok=True)
            (work / name).touch()
        # Only the platform types and XNU services are mocked. Compile the
        # installed IRQ handler and its normal register access/error checks.
        (work / "GaokunA690.h").touch()
        for name in ("GaokunIrq.cpp", "GaokunIrq.h", "GaokunWait.inc", "GaokunDisplayWake.inc"):
            (work / name).write_text(source(name), encoding="utf8")
        stats = source("GaokunStats.inc")
        (work / "query.inc").write_text(stats[:stats.index('extern "C" void gaokun_client_sample')],
                                         encoding="utf8")
        exe = work / ("egate.exe" if os.name == "nt" else "egate")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-pthread", "-Wall", "-Wextra", "-Werror", *flags,
                        "-DGK3_DEVICE=1", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=1",
                        f"-DBASELINE={int(baseline)}", "-I", work, "-I", GPU,
                        Path(__file__).with_suffix(".cpp"), "-o", exe], check=True)
        subprocess.run([exe], check=True, timeout=15)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--compare", action="store_true")
    args = parser.parse_args()
    if args.compare:
        run(args, True)
    run(args, False)
