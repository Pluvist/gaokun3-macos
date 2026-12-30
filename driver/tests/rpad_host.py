# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline replay using the working tree driver and the pinned sheng codec."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import tomllib

here = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument("--root", type=Path, default=here.parent)
parser.add_argument("--tree", type=Path)
parser.add_argument("--sanitize", action="store_true")
args = parser.parse_args()
root = args.root.resolve()
tree = (args.tree or root).resolve()
native = tree / "board/gaokun3/native"
source = (native / "GaokunBoardHid.cpp").read_text(encoding="utf-8")
pins = tomllib.loads((root / "pins/sources.lock.toml").read_text(encoding="utf-8"))["kernel_src"]
rev = pins["UniXNU/UniXNU-sheng"]["commit"]


def pinned(name):
    return subprocess.check_output(["git", "-C", root / ".build/src/UniXNU-sheng",
                                    "show", f"{rev}:package/{name}"]).decode()


def section(start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


# Extract the same pure pointer implementation as tools/_lib/board_drivers.py.
codec = pinned("Wn8030.c")
put = next(line for line in codec.splitlines() if line.startswith("static void put_le16("))
with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "codec.inc").write_text(pinned("Wn8030.h") + "\n" + put + "\n" +
                                    codec[codec.index("#define WN8030_SCROLL_COUNTS "):], encoding="utf-8")
    (work / "trackpad.inc").write_text(
        section("    gkpad::Features features", "    bool send(") +
        section("    IOReturn setReport(", "    static GaokunTrackpad *make").replace(" override", ""),
        encoding="utf-8")
    (work / "cover.inc").write_text(
        section("    int32_t smX[", "    unsigned stopping=") +
        section("    void deliver(", "    bool submitSlot("), encoding="utf-8")
    exe = work / "rpad.exe"
    flags = ["-O1", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else ["-O2"]
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    *flags, "-I", native, "-I", work, here / "rpad_host.cpp", "-o", exe], check=True)
    raise SystemExit(subprocess.run([exe]).returncode)
