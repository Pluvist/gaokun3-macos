# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build the standalone C++17 host replay. Optional local pinned C oracle."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PIN = "287888cab4aa6b9285dd2ace34a462cb0f1e3ffe"


def oracle(repo, work, env):
    def git(*args):
        return subprocess.check_output(["git", "-C", repo, *args], env=env)

    if git("rev-parse", "HEAD").decode().strip() != PIN:
        raise SystemExit("expected local Snapdragon-Hackintosh HEAD " + PIN)
    extra = ["-DHCDSP_REFERENCE", "-I", work]
    for folder, core, parser in [
        ("native-cdsp", "X1ECdspCore", "x1e_cdsp_parse_rsp"),
        ("native-display", "X1EFastRpcCore", "x1e_frpc_parse_rsp"),
    ]:
        prefix = f"HEAD:tools/stage1-kc/{folder}/{core}."
        (work / (core + ".h")).write_bytes(git("show", prefix + "h"))
        # Only compile each core through its pure SMQ reply parser.
        source = git("show", prefix + "c")
        end = source.index(b"\n}", source.index(f"int {parser}(".encode())) + 2
        c_file = work / (core + ".c")
        c_file.write_bytes(source[:end] + b"\n")
        obj = work / (core + ".o")
        subprocess.run([os.getenv("CC", "clang"), "-std=c11", "-O2", "-c", c_file,
                        "-o", obj], check=True, env=env)
        extra.append(obj)
    return extra


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, help="local Snapdragon-Hackintosh checkout")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hcdsp-", dir=ROOT) as tmp:
        work = Path(tmp)
        env = dict(os.environ, TEMP=tmp, TMP=tmp, TMPDIR=tmp)
        exe = work / ("hcdsp.exe" if os.name == "nt" else "hcdsp")
        flags = [os.getenv("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                 "-pedantic", "-I", ROOT / "tools/npu", "-I", ROOT / "board/gaokun3/native/Cdsp"]
        subprocess.run([*flags, "-ffreestanding", "-fsyntax-only", "-x", "c++", "-"],
                       input=b'#include "SmqChannel.h"\n', check=True, env=env)
        extra = oracle(args.reference, work, env) if args.reference else []
        subprocess.run([*flags, "-O2", ROOT / "tests/hcdsp_replay.cpp", *extra, "-o", exe],
                       check=True, env=env)
        subprocess.run([exe], check=True, env=env)


if __name__ == "__main__":
    main()
