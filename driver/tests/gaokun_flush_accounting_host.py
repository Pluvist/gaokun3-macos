# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run python -B tests/gaokun_flush_accounting_host.py [--cxx clang++]."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


def run(cxx):
    source = Path(__file__).resolve().with_suffix(".cpp")
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        for name in ("kern/clock.h", "mach/mach_time.h", "kern/thread.h",
                     "kern/sched_prim.h", "kern/cpu_data.h", "IOKit/IOLib.h", "IOKit/IOLocks.h"):
            header = tmp / name
            header.parent.mkdir(exist_ok=True)
            header.touch()
        exe = tmp / "flush_accounting.exe"
        subprocess.run([cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-DKERNEL=1", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=1",
                        "-I", tmp, "-I", source.parents[1] / "gpu/native", source, "-o", exe],
                       check=True, timeout=60)
        env = os.environ.copy()
        if os.name == "nt" and Path(cxx).is_file():
            # An explicit LLVM-MinGW compiler path need not be on PATH.
            # std::thread uses the runtime DLLs next to that compiler.
            env["PATH"] = str(Path(cxx).resolve().parent) + os.pathsep + env["PATH"]
        subprocess.run([exe], check=True, timeout=10, env=env)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    run(parser.parse_args().cxx)
