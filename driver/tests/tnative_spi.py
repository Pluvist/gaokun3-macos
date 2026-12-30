# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the real SPI routing and native HID path with synthetic HX tracks."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=here.parent)
    parser.add_argument("--touch", type=Path, help="override GaokunTouch.cpp")
    parser.add_argument("--compare", type=Path, help="also replay this baseline and compare every report")
    parser.add_argument("--build-dir", type=Path, help="existing cache containing touchref")
    args = parser.parse_args()
    root = args.root.resolve()
    native = root / "board/gaokun3/native"
    sys.path.insert(0, str(root / "tools/_lib"))
    import native_touch

    native_touch.X = (args.build_dir or root / ".build").resolve()
    for name in ("TouchNative.h", "TouchScreenHid.h"):
        header = native_touch.X / "touchref/package/PianoTouch" / name
        if not header.is_file():
            parser.error(f"offline test requires cached {header}")

    with tempfile.TemporaryDirectory(prefix="native-spi-") as directory:
        work = Path(directory)
        native_touch.digitizer(work)  # same pinned headers and adaptations as device builds
        exe = work / ("replay.exe" if os.name == "nt" else "replay")

        def replay(path, main_board):
            source = path.read_text(encoding="utf-8")
            start = source.index("bool routed=count!=0;")
            end = source.index("active=routed;", start) + len("active=routed;")
            (work / "route.inc").write_text(source[start:end], encoding="utf-8")
            # Include flushRelease, direct, isNative and frame as one block.
            start = source.index("bool flushRelease() {")
            end = source.index("\n};", start)
            (work / "dispatch.inc").write_text(source[start:end], encoding="utf-8")
            subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O2",
                            "-Wall", "-Wextra", "-Werror", *shlex.split(os.getenv("CXXFLAGS", "")),
                            "-UNDEBUG", "-DGK3_NATIVE_TOUCH=1", "-DGK3_SPI=1",
                            f"-DGK3_MAIN={main_board}", "-I", work, "-I", native,
                            here / "tnative_spi.cpp", "-o", exe], check=True)
            trace = work / "reports.bin"
            subprocess.run([exe, trace], check=True)
            return trace.read_bytes()

        for main_board in (1, 0):
            data = replay(args.touch or native / "GaokunTouch.cpp", main_board)
            if args.compare:
                if data != replay(args.compare, main_board):
                    raise SystemExit(f"GK3_MAIN={main_board}: scan/report streams differ")
                print(f"GK3_MAIN={main_board}: identical {len(data)} bytes including scan boundaries")


if __name__ == "__main__":
    main()
