# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the generated submit path. --reproduce expects the old late wait."""
import argparse
import ast
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--generator", type=Path, help="Override just the staged Publish.cpp generator")
    parser.add_argument("--cxx", default="clang++")
    parser.add_argument("--reproduce", action="store_true")
    args = parser.parse_args()
    root = args.root.resolve()
    native = root / "gpu/native"
    generator = args.generator or root / "tools/_lib/desktop_gpu.py"
    tree = ast.parse(generator.read_text(encoding="utf8"))
    pace, = [ast.literal_eval(n.value) for n in ast.walk(tree)
             if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "pace_new"
                                                 for t in n.targets)]
    tail, = [line[1:] for line in (native / "preflight.patch").read_text(encoding="utf8").splitlines()
             if line.startswith("+        if(!handled)status=connection->live_?")]
    with tempfile.TemporaryDirectory() as work:
        tmp = Path(work)
        for header in ("kern/clock.h", "kern/thread.h", "kern/sched_prim.h",
                       "kern/cpu_data.h", "IOKit/IOLib.h"):
            (tmp / header).parent.mkdir(exist_ok=True)
            (tmp / header).touch()
        (tmp / "dispatch.inc").write_text(pace + "\n" + tail + "\n", encoding="utf8")
        out = tmp / "gpu_submit_gap.exe"
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=0", "-I", tmp, "-I", native,
                        Path(__file__).with_suffix(".cpp"), "-o", out], check=True, timeout=45)
        raise SystemExit(subprocess.run([out] + (["--reproduce"] if args.reproduce else []),
                                        timeout=10).returncode)


if __name__ == "__main__":
    main()
