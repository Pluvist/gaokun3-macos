# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the production DCVS worker through GaokunDesktop's registry publisher."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    source = Path(__file__).resolve().with_suffix(".cpp")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=source.parents[1])
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    args = parser.parse_args()
    native = args.root / "gpu/native"
    desktop = (native / "GaokunDesktop.cpp").read_text(encoding="utf-8")
    begin = desktop.index("IOService *publishedAcc;")
    end = desktop.index("\n}", desktop.index("void publishPerfStats(", begin)) + 2
    # Reuse the clock, OPP, HFI and kernel stubs without the existing mock
    # publisher or its test driver. Inject a failed hardware read at the stub.
    eco = (args.root / "tests/ecogpu_host.cpp").read_text(encoding="utf-8")
    eco = eco[:eco.index('#ifndef GK_ECO_BASELINE\n#include "ecogpu_perf_replay.inc"')]
    where = eco.index("{", eco.index("unsigned gaokun::telemetry::readCounters(")) + 1
    eco = eco[:where] + "\n    if (failRead) return 4;" + eco[where:]
    with tempfile.TemporaryDirectory() as folder:
        work = Path(folder)
        for name in ("kern/clock.h", "kern/thread.h", "kern/cpu_data.h", "pexpert/pexpert.h"):
            header = work / name
            header.parent.mkdir(exist_ok=True)
            header.touch()
        (work / "eco_stubs.inc").write_text(eco + "\n#endif\n", encoding="utf-8")
        (work / "publisher.inc").write_text(desktop[begin:end], encoding="utf-8")
        exe = work / "gpu_registry.exe"
        subprocess.run([args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", work, "-I", native, source, "-o", exe], check=True, timeout=60)
        env = os.environ.copy()
        if os.name == "nt" and Path(args.cxx).is_file():
            env["PATH"] = str(Path(args.cxx).resolve().parent) + os.pathsep + env["PATH"]
        subprocess.run([exe], env=env, check=True, timeout=15)


if __name__ == "__main__":
    main()
