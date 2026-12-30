# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the A690 DCVS worker. Optionally pass --baseline PATH/to/old/gpu/native."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path)
    args = parser.parse_args()
    source = Path(__file__).resolve().with_suffix(".cpp")
    native = source.parents[1] / "gpu/native"
    with tempfile.TemporaryDirectory() as folder:
        work = Path(folder)
        (work / "pexpert").mkdir()
        (work / "pexpert/pexpert.h").touch()
        (work / "kern").mkdir()
        for name in ("clock.h", "thread.h", "cpu_data.h"):
            (work / "kern" / name).touch()
        common = [os.environ.get("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                  "-fno-exceptions", "-fno-rtti", "-I", work, source]
        subprocess.run([*common, "-I", native, "--target=arm64-apple-darwin", "-ffreestanding",
                        "-fsyntax-only"], check=True)
        print("PASS arm64 syntax with kernel stubs", flush=True)
        for headers, report in ((args.baseline, True), (native, False)):
            if headers is None:
                continue
            exe = work / ("worker.exe" if os.name == "nt" else "worker")
            subprocess.run([*common, *(["-DGK_ECO_BASELINE"] if report else []), "-I", headers, "-O1", "-fsanitize=address,undefined",
                            "-fno-sanitize-recover=all", "-o", exe], check=True)
            print(headers, flush=True)
            subprocess.run([exe, *(["report"] if report else [])],
                           check=True, timeout=20)


if __name__ == "__main__":
    main()
