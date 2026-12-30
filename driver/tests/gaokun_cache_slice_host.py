#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compare the actual A690 cache walk with the pinned linear walk per slice."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
GPU = ROOT / "gpu/native"


def get_method(path):
    methods = re.findall(r"^IOReturn NativeAdrenoMemory::maintainImported\(.*?^\}$",
                         path.read_text(encoding="utf-8"), re.M | re.S)
    if len(methods) != 1:
        raise ValueError(f"{path}: expected one maintainImported method")
    return methods[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--src", type=Path, required=True, help="parent of pinned Adreno650")
    parser.add_argument("--sanitize", action="store_true")
    parser.add_argument("--cxx", default="clang++")
    args = parser.parse_args()
    src = args.src.resolve() / "Adreno650"
    name = "NativeAdrenoMemory.cpp"
    header = (src / "NativeAdrenoMemory.h").read_text(encoding="utf-8")
    with tempfile.TemporaryDirectory(prefix="gaokun-cache-") as tmp:
        out = Path(tmp)
        unit = out / name
        unit.write_bytes((src / name).read_text(encoding="utf-8").encode())
        original = get_method(unit).replace("::maintainImported(", "::linear(")
        for patch in ("a690-host16k.patch", "parallel-cache.patch"):
            subprocess.run(["git", "-c", "core.autocrlf=false", "apply", "--no-index",
                            "--include=" + name, "-"], cwd=out, check=True,
                           input=(GPU / patch).read_text(encoding="utf-8").encode())
        declarations = []
        for prefix in ("struct NativeAdrenoPhysicalSpan ", "enum NativeAdrenoCacheOperation "):
            (line,) = [line for line in header.splitlines() if line.startswith(prefix)]
            declarations.append(line)
        (out / "types.inc").write_bytes("\n".join(declarations).encode())
        (out / "cache.inc").write_bytes((original + "\n" + get_method(unit) + "\n").encode())
        exe = out / "cache.exe"
        opts = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        *opts, "-I", str(out), "-I", str(GPU), "-I",
                        str(ROOT / "board/gaokun3/display"), str(Path(__file__).with_suffix(".cpp")),
                        "-o", str(exe)], cwd=out, check=True)
        subprocess.run([str(exe)], cwd=out, check=True)


if __name__ == "__main__":
    main()
