#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the Gen1 session tests against make fetch pins without an XNU SDK."""
from pathlib import Path
import subprocess as sp
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import iris
import iris_decode
import iris_vt


def run(work):
    native = ROOT / "board/gaokun3/native"
    vt = iris_vt.stage(work)
    iris.common(work)
    iris.gen1(work)
    if sys.platform == "win32":
        # The board includes XNU's sys/errno.h. MinGW provides errno.h.
        (work / "sys").mkdir()
        (work / "sys/errno.h").write_text("#include <errno.h>\n")
    flags = ["-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
             "-Wno-unused-function", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
             "-DQCOM_IRIS_HEAP_TABLES=1", "-I", vt, "-I", native / "iris", "-I", work, "-I", native]
    objects = []
    for src in [*iris_decode.stage(work), native / "GaokunVideoPackets.c",
                vt / "IrisSessionBase.c", native / "iris/GaokunIrisSession.cpp"]:
        obj = work / (src.stem + ".o")
        cc = ["clang", "-std=gnu11"] if src.suffix == ".c" else ["clang++", "-std=gnu++20"]
        sp.run([*cc, *flags, "-c", src, "-o", obj], check=True)
        objects.append(obj)
    for name in ("iris_session_host", "video_tune_session_host"):
        exe = work / (name + (".exe" if sys.platform == "win32" else ""))
        sp.run(["clang++", "-std=gnu++20", *flags, ROOT / "tests" / (name + ".cpp"),
                *objects, "-o", exe], check=True)
        sp.run([exe], check=True, timeout=15)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        run(Path(folder))
