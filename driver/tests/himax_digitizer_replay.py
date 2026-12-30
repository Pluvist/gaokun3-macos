#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline HX frame to native HID replay. Requires cached HX and PianoTouch pins."""
import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

TEST = Path(__file__).resolve()


def cached(directory, base, name, digest):
    # Replace the downloader itself, including on a missing or corrupt pin.
    path = directory / name
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"pin mismatch: {path}")
    return data.decode("utf8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=TEST.parents[1])
    parser.add_argument("--build-dir", type=Path, help="cache with linux/himax and touchref/package/PianoTouch")
    parser.add_argument("--sanitize", action="store_true", help="repeat with trapping UBSan")
    args = parser.parse_args()
    root = args.root.resolve()
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(root / "tools/_lib"))
    import native_touch

    native_touch.X = (args.build_dir or root / ".build").resolve()
    native = root / "board/gaokun3/native"
    with tempfile.TemporaryDirectory(prefix="hx-hid-") as tmp:
        work = Path(tmp)
        with patch.object(native_touch, "pinned", cached):
            native_touch.himax_tracker(work)
            native_touch.digitizer(work)

        def replay(mode):
            flags = [*mode, "-Wall", "-Wextra", "-Werror", "-DGK3_MAIN=1",
                     "-I", work, "-I", native / "Himax", "-I", native]
            objects = []
            for src in (work / "hx-algo.c", native / "Himax/HimaxFrame.c"):
                obj = work / (src.stem + ".o")
                subprocess.run([os.environ.get("CC", "clang"), "-std=gnu11", *flags,
                                "-c", src, "-o", obj], check=True)
                objects.append(obj)
            exe = work / "hx-hid.exe"
            subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", *flags,
                            "-DGK3_NATIVE_TOUCH=1", "-fno-rtti", "-fno-exceptions",
                            TEST.with_suffix(".cpp"), *objects, "-o", exe], check=True)
            return subprocess.check_output([exe], text=True, timeout=30)

        output = replay(["-O2"])
        if args.sanitize:
            if replay(["-O1", "-fsanitize=undefined", "-fsanitize-trap=undefined"]) != output:
                raise RuntimeError("UBSan and optimized replay results differ")
        print(output, end="")
        if args.sanitize:
            print("PASS UBSan replay matches optimized results")


if __name__ == "__main__":
    main()
