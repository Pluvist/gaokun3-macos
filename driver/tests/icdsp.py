# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the application port over two pinned GLINK peers. Host memory only."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PIN = "287888cab4aa6b9285dd2ace34a462cb0f1e3ffe"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", required=True, type=Path,
                        help="local sqlsec/Snapdragon-Hackintosh checkout")
    parser.add_argument("--sanitize", action="store_true",
                        help="instrument both GLINK peers and the C++ replay with ASan and UBSan")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="icdsp-", dir=ROOT) as tmp:
        work = Path(tmp)
        env = dict(os.environ, TEMP=tmp, TMP=tmp, TMPDIR=tmp)

        def git(*cmd):
            return subprocess.check_output(["git", "-C", args.reference, *cmd], env=env)

        if git("rev-parse", "HEAD").decode().strip() != PIN:
            raise SystemExit("expected local Snapdragon-Hackintosh HEAD " + PIN)
        for name in ("QcomGlink.h", "QcomGlink.c"):
            (work / name).write_bytes(git("show", "HEAD:tools/stage1-kc/native-display/" + name))
        obj = work / "glink.o"
        exe = work / ("icdsp.exe" if os.name == "nt" else "icdsp")
        build = (["-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
                 if args.sanitize else ["-O2"])
        subprocess.run([os.getenv("CC", "clang"), "-std=c11", *build, "-c",
                        work / "QcomGlink.c", "-o", obj], env=env, check=True)
        flags = [os.getenv("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                 "-pedantic", "-I", work, "-I", ROOT / "tools/npu",
                 "-I", ROOT / "board/gaokun3/native/Cdsp"]
        subprocess.run([*flags, "-ffreestanding", "-fno-exceptions", "-fno-rtti",
                        "-fsyntax-only", "-x", "c++", "-"],
                       input=b'#include "GlinkSmqPort.h"\n', env=env, check=True)
        subprocess.run([*flags, *build, ROOT / "tests/icdsp_glink.cpp", obj, "-o", exe],
                       env=env, check=True)
        # Fresh processes reset the codec's in-memory allocator. Carry only
        # the captured reply across this boundary, never a live C++ object.
        old = subprocess.check_output([exe, "capture"], env=env, text=True).strip()
        subprocess.run([exe, "restart", old], env=env, check=True)
        subprocess.run([exe], env=env, check=True)


if __name__ == "__main__":
    main()
