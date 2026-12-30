#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the patched R35 battery reader and publisher without hardware."""
import argparse
import os
import shlex
import subprocess
import tempfile
from pathlib import Path

from test_lid_standby import ROOT, board_drivers, write_stubs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--r35", type=Path, help="local unpatched GaokunEcBattery.cpp from the R35 pin")
    args = parser.parse_args()
    board = ROOT / "board/gaokun3"
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        write_stubs(work)
        src = work / "GaokunEcBattery.cpp"
        original = args.r35.read_text() if args.r35 else board_drivers.source(src.name)
        src.write_bytes(original.encode())
        subprocess.run(["git", "apply", "--no-index", board / "patches/r35/battery.patch"],
                       cwd=work, check=True)
        # Keep the real worker, EC requests, pacing, decoders and IOKit publisher.
        # Substitute only hardware initialization and the two bus transfers.
        driver = src.read_text()
        transport = """
  bool init() { return true; }
  int xferWrite(uint8_t, const uint8_t *, uint32_t, bool);
  int xferRead(uint8_t, uint8_t *, uint32_t);
"""
        src.write_text(
            driver[:driver.index("  static inline uint32_t rd32(")] + transport
            + driver[driver.index("  int ecRequest("):]
        )
        exe = work / "ec_tune.exe"
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                        "-Wno-unused-const-variable", "-Wno-unused-variable",
                        *shlex.split(os.environ.get("CXXFLAGS", "")), "-UNDEBUG", "-I", work,
                        "-I", board / "native", Path(__file__).with_suffix(".cpp"), "-o", exe],
                       check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    main()
