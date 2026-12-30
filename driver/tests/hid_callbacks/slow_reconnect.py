# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline IF2 lifecycle replay. The optional before tree must reproduce the old failure."""
import argparse
import os
from pathlib import Path
import runpy
import subprocess
import tempfile

here = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument("--root", type=Path, default=here.parents[1])
parser.add_argument("--before", type=Path)
parser.add_argument("--work", type=Path)
args = parser.parse_args()
root = args.root.resolve()
callbacks = root / "tests/hid_callbacks"
native = Path("board/gaokun3/native")
os.environ.update(GIT_NO_LAZY_FETCH="1", GIT_ALLOW_PROTOCOL="none", GIT_OPTIONAL_LOCKS="0",
                  GIT_TERMINAL_PROMPT="0")
if args.work:
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    os.environ.update(TEMP=str(work), TMP=str(work), TMPDIR=str(work))
fixture = runpy.run_path(str(callbacks / "run.py"))
with tempfile.TemporaryDirectory(dir=args.work) as tmp:
    folder = Path(tmp).resolve()
    fixture["prepare"](folder)
    fixture["generate"](folder)
    host = (callbacks / "host.h").read_text(encoding="utf-8")
    site = "        ++reports;\n        for(unsigned i=12;i<b->length;i+=9)"
    if host.count(site) != 1:
        raise RuntimeError("Review the mock trackpad report injection site")
    hook = "        extern bool rejectPad(IOService *,Buffer *);\n        if(rejectPad(provider,b))return 19;\n"
    (folder / "slow_host.h").write_text(host.replace(site, hook + site), encoding="utf-8")
    trees = [("candidate", here.parents[1], 0, 0)]
    if args.before:
        trees.insert(0, ("before", args.before.resolve(), 1, 8))
    for name, tree, expected, failures in trees:
        exe = folder / (name + ".exe")
        dep = folder / (name + ".d")
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-g",
                        "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-MD", "-MF", dep, "-I", folder, "-I", tree / native,
                        "-idirafter", root / native, here / "slow_reconnect.cpp", "-o", exe], check=True)
        header = (tree / native / "GaokunTrackpad.h").as_posix()
        if header not in dep.read_text(encoding="utf-8").replace("\\ ", " ").replace("\\", "/"):
            raise RuntimeError(f"Compiler did not select {header}")
        result = subprocess.run([exe], text=True, stdout=subprocess.PIPE, timeout=25)
        line = (f"cases=16 scans=4096 stale_partial={failures} restarts={failures} "
                "late_suppressed=16 clean_clicks=16")
        print(name, result.stdout.strip(), "exit", result.returncode, flush=True)
        if result.returncode != expected or line not in result.stdout.splitlines():
            raise SystemExit(f"Unexpected {name} replay result")
