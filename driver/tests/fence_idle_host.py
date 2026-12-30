# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run python -B tests/fence_idle_host.py [--cxx clang++] [--baseline a8e3124]."""
import argparse
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def run(cxx, baseline):
    with tempfile.TemporaryDirectory() as work:
        tmp = Path(work)
        # Provide XNU declarations in the fixture. Compile the original wait
        # implementation, with the independent display callback disabled.
        for name in ("kern/clock.h", "kern/thread.h", "kern/sched_prim.h",
                     "kern/cpu_data.h", "IOKit/IOLib.h"):
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        if baseline:
            (tmp / "GaokunWait.inc").write_bytes(subprocess.check_output(
                ["git", "show", f"{baseline}:gpu/native/GaokunWait.inc"], cwd=ROOT))
        out = tmp / "fence_idle.exe"
        subprocess.run([cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", tmp, "-I", ROOT / "gpu/native", "-DGK3_DISPLAY_IRQ=0",
                        "-DGK3_MAIN=1", f"-DBASELINE={int(bool(baseline))}",
                        ROOT / "tests/fence_idle_host.cpp", "-o", out], check=True)
        subprocess.run([out], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default="clang++")
    parser.add_argument("--baseline", help="Measure the original waits at this revision")
    args = parser.parse_args()
    run(args.cxx, args.baseline)
