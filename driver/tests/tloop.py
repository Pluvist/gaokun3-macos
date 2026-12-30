#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the actual SPI and I2C workers against a deterministic host clock and HID."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=here.parent, help="source tree to exercise")
    parser.add_argument("--profile", action="store_true", help="print metrics even on an older tree")
    args = parser.parse_args()
    native = args.root.resolve() / "board/gaokun3/native"
    source = (native / "GaokunTouch.cpp").read_text(encoding="utf-8")
    with tempfile.TemporaryDirectory() as work:
        tmp = Path(work)
        loops = (source[source.index("void poll(GaokunTouch *touch)"):
                        source.index("bool configurePanelWithRetry(")]
                 + source[source.index("bool runSpi()"):source.index("\n#endif\nvoid start(")])
        if "static struct TouchTiming {" in source:
            loops = source[source.index("static struct TouchTiming {"):
                           source.index('extern "C" int gaokun_touch_read(')] + loops
        (tmp / "workers.inc").write_text(loops, encoding="utf-8")
        start = source.index("    void frame(unsigned count,")
        frame = source[start:source.index("\n};", start)]
        (tmp / "pointer.inc").write_text(frame, encoding="utf-8")
        exe = tmp / "tloop.exe"
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall", "-Wextra",
                        "-Werror", *shlex.split(os.environ.get("CXXFLAGS", "")), "-UNDEBUG",
                        "-I", native, "-I", tmp, here / "tloop.cpp", "-o", exe], check=True)
        subprocess.run([exe, *(["--profile"] if args.profile else [])], check=True)


if __name__ == "__main__":
    main()
