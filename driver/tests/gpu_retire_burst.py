# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the stable A690 FIFO retirement bodies without downloading driver sources."""
import argparse
import ast
import os
from pathlib import Path
import subprocess
import tempfile


def extract(generator, native):
    tree = ast.parse(generator.read_text(encoding="utf8"))

    def literal(name):
        node, = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                 and any(isinstance(t, ast.Name) and t.id == name for t in n.targets)]
        return ast.literal_eval(node.value)

    # Keep the generated release path including its later stable-build patch.
    marker = "IOReturn NativeAdrenoSubmit::release(Job &job)"
    release = literal("rel_new")
    release = release[release.index(marker):]
    patch = (native / "ro-cache-skip.patch").read_text(encoding="utf8")
    hunk = patch.split("--- a/NativeAdrenoSubmit.cpp\n", 1)[1].split("\n@@ ")[1]
    context = hunk.splitlines()[1:]
    old, new = ("\n".join(line[1:] for line in context if not line.startswith(skip))
                for skip in ("+", "-"))
    if marker not in hunk or release.count(old) != 1:
        raise ValueError("stable release hunk changed")
    return release.replace(old, new) + "\n" + literal("sc_retire_new") + "\n"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    src = Path(__file__).resolve().with_suffix(".cpp")
    p.add_argument("--root", type=Path, default=src.parents[1])
    p.add_argument("--generator", type=Path)
    p.add_argument("--baseline", action="store_true", help="expect original per-job lookups")
    p.add_argument("--sanitize", action="store_true", help="enable ASan and UBSan")
    p.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    args = p.parse_args()
    gen = args.generator or args.root / "tools/_lib/desktop_gpu.py"
    native = args.root / "gpu/native"
    env = os.environ.copy()
    if os.name == "nt" and Path(args.cxx).is_file():
        env["PATH"] = str(Path(args.cxx).resolve().parent) + os.pathsep + env["PATH"]
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        for name in ("kern/clock.h", "kern/thread.h", "kern/sched_prim.h",
                     "kern/cpu_data.h", "IOKit/IOLib.h", "mach/mach_time.h"):
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        (tmp / "retire.inc").write_text(extract(gen, native), encoding="utf8")
        exe = tmp / "retire.exe"
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", *flags,
                        "-DKERNEL=1", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=0",
                        f"-DBASELINE={int(args.baseline)}", "-I", tmp, "-I", native,
                        src, "-o", exe], check=True, timeout=60, env=env)
        subprocess.run([exe], check=True, timeout=15, env=env)


if __name__ == "__main__":
    main()
