# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the real FrameTrace bridge with a synthetic nanosecond clock."""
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
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as folder:
        work = Path(folder)
        for name, body in {
            "IOKit/IOLib.h": "#include <stdint.h>\n",
            "kern/clock.h": "void absolutetime_to_nanoseconds(uint64_t, uint64_t *);\n",
            "mach/mach_time.h": "uint64_t mach_absolute_time();\n",
            "sys/systm.h": "#include <stdio.h>\n",
        }.items():
            header = work / name
            header.parent.mkdir(exist_ok=True)
            header.write_text(body, encoding="utf-8")
        exe = work / ("trace.exe" if os.name == "nt" else "trace")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-DGK3_MAIN=1", *flags, "-I", work, "-I", args.root / "gpu/native",
                        source, args.root / "board/gaokun3/native/GaokunFrameTraceBridge.cpp",
                        "-o", exe], check=True, timeout=60)
        env = os.environ.copy()
        if os.name == "nt" and Path(args.cxx).is_file():
            env["PATH"] = str(Path(args.cxx).resolve().parent) + os.pathsep + env["PATH"]
        return subprocess.run([exe], env=env, timeout=30).returncode


if __name__ == "__main__":
    raise SystemExit(main())
