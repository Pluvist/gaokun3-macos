#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Replay SPI reads through the production HX solver, using only cached pins."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=here.parent)
    parser.add_argument("--native", type=Path, help="alternate board/gaokun3/native for a replay")
    parser.add_argument("--ubsan", action="store_true", help="stop on undefined behaviour")
    args = parser.parse_args()
    root = args.root.resolve()
    native = (args.native or root / "board/gaokun3/native").resolve()
    himax = native / "Himax"
    for name in ("hx-algo.c", "hx-algo.h"):
        pin = root / ".build/linux/himax" / name
        if not pin.is_file():
            parser.error(f"missing cached pin {pin}")
    sys.path.insert(0, str(root / "tools/_lib"))
    import native_touch
    native_touch.X = root / ".build"
    spi = (himax / "GaokunSpi.cpp").read_text(encoding="utf-8")

    def function(name):
        start = spi.index(name)
        return spi[start:spi.index("\n}", start) + 2]

    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        native_touch.himax_tracker(work)
        code = "\n".join(map(function, ("int readAndDecodeOnce(", "bool geniPending(",
                                         "void clearSpiContacts(", "int sampleSpi(")))
        # The fixture arms IRQ delivery, so no polled MMIO barrier should execute.
        code = code.replace('__asm__ volatile("dsb st":::"memory");', "abort();")
        (work / "spi.inc").write_text(code, encoding="utf-8")
        flags = ["-O2", "-Wall", "-Wextra", "-Werror", "-DGK3_MAIN=1", "-DGK3_NATIVE_TOUCH=1",
                 "-I", str(work), "-I", str(himax), "-I", str(native)]
        if args.ubsan:
            flags += ["-fsanitize=undefined", "-fno-sanitize-recover=all"]
        for src in (work / "hx-algo.c", himax / "HimaxFrame.c"):
            subprocess.run(["clang", "-std=gnu11", *flags, "-c", src, "-o", work / (src.stem + ".o")],
                           check=True)
        exe = work / "interval.exe"
        subprocess.run(["clang++", "-std=gnu++17", *flags, here / "himax_spi_interval.cpp",
                        work / "hx-algo.o", work / "HimaxFrame.o", "-o", exe], check=True)
        return subprocess.run([exe], timeout=30).returncode


if __name__ == "__main__":
    sys.exit(main())
