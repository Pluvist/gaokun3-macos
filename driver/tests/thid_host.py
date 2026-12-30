# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run python -B tests/thid_host.py [--build-dir /path/to/cached/.build]."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import native_touch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=native_touch.X)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    args = parser.parse_args()
    native_touch.X = args.build_dir
    # Use the device build's hash checks and adaptations, offline.
    source = native_touch.X / "touchref/package/PianoTouch"
    for name in ("TouchNative.h", "TouchScreenHid.h"):
        if not (source / name).is_file():
            parser.error(f"missing {source / name} from the native touch build")
    with tempfile.TemporaryDirectory() as work:
        out = Path(work)
        native_touch.digitizer(out)
        exe = out / "thid_host.exe"
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-fno-exceptions", "-fno-rtti", "-DGK3_NATIVE_TOUCH=1",
                        "-I", out, "-I", ROOT / "board/gaokun3/native",
                        ROOT / "tests/thid_host.cpp", "-o", exe], check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    main()
