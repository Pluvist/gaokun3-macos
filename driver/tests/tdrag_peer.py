# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the SPI reporting branch against the real pointer and HID encoder."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=here.parent, help="upstream source root")
    parser.add_argument("--include", type=Path, help="override just the pointer header")
    args = parser.parse_args()
    native = args.root.resolve() / "board/gaokun3/native"
    source = (native / "GaokunTouch.cpp").read_text(encoding="utf-8")
    start = source.index("bool routed=count!=0;")
    end = source.index("active=routed;", start) + len("active=routed;")
    frame = source.index("void frame(unsigned count,")
    with tempfile.TemporaryDirectory(prefix="tdrag-peer-") as directory:
        work = Path(directory)
        (work / "route.inc").write_text(source[start:end], encoding="utf-8")
        (work / "frame.inc").write_text(source[frame:source.index("\n};", frame)],
                                        encoding="utf-8")
        include = []
        if args.include:
            if not (args.include / "GaokunTouchPointer.h").is_file():
                parser.error("missing override header")
            include = ["-I", args.include.resolve()]
        exe = work / ("peer.exe" if os.name == "nt" else "peer")
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O2",
                        "-Wall", "-Wextra", "-Werror", *shlex.split(os.getenv("CXXFLAGS", "")),
                        "-UNDEBUG", *include,
                        "-I", native, "-I", work, here / "tdrag_peer.cpp",
                        "-o", exe], check=True)
        raise SystemExit(subprocess.run([exe]).returncode)


if __name__ == "__main__":
    main()
