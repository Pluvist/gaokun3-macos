#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline host test. Supply a pinned Adreno740 checkout and optionally a local
pre-bounds revision of cache-scope.patch for paired cacheBlocker measurements.
"""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile


def require_one(pattern, source):
    hits = re.findall(pattern, source, re.M | re.S)
    if len(hits) != 1:
        raise ValueError(f"expected one match for {pattern!r}, got {len(hits)}")
    return hits[0]


def blocker(patch, name):
    # Only the added function, with '+' diff markers removed, no body edits.
    body = require_one(r"^(\+uint32_t NativeAdrenoVm::cacheBlocker\(.*?^\+\})$", patch)
    if not all(line.startswith("+") for line in body.splitlines()):
        raise ValueError("cacheBlocker no longer a contiguous addition")
    return "\n".join(line[1:] for line in body.splitlines()).replace(
        "NativeAdrenoVm::cacheBlocker(", f"NativeAdrenoVm::{name}(", 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--adreno", type=Path)
    parser.add_argument("--work", type=Path, default=Path(tempfile.gettempdir()))
    parser.add_argument("--cxx", default="clang++")
    parser.add_argument("--baseline", help="local git commit containing pre-bounds cache-scope.patch")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sanitize", action="store_true")
    mode.add_argument("--bench", action="store_true")
    args = parser.parse_args()
    if args.bench and not args.baseline:
        parser.error("--bench requires --baseline")

    root = args.root.resolve()
    gpu = root / "gpu/native"
    pinned = root / ".build/src/Adreno740"
    if not (pinned / "NativeAdrenoVmAlias.h").is_file():
        pinned = root / ".build/upstream/Adreno740"
    dep = (args.adreno or pinned).resolve()
    index = (dep / "NativeAdrenoVmAlias.h").read_bytes().replace(b"\r\n", b"\n")
    # Both Adreno740 pins (fabdf173, 0bd6c5e4) use the same index.
    if hashlib.sha256(index).hexdigest() != "35fe908bd80389a18e395eb3bfdd5a40cb2c133fe6634dbead8d68cf2822eeea":
        raise ValueError("unrecognized NativeAdrenoVmAlias.h, review the dependency pin")
    span = require_one(r"^struct NativeAdrenoPhysicalSpan \{[^\n]+?\};",
                       (dep / "NativeAdrenoMemory.h").read_text(encoding="utf-8"))
    patch = (gpu / "cache-scope.patch").read_text(encoding="utf-8")
    capacity = require_one(r"^\+    static constexpr unsigned cacheOrderCount=(\d+);$", patch)
    definitions = blocker(patch, "cacheBlocker")
    env = os.environ.copy()
    if args.baseline:
        if not re.fullmatch("[0-9a-fA-F]{40}", args.baseline):
            parser.error("use the full local commit SHA for --baseline")
        old = subprocess.check_output(
            ["git", "-C", str(root), "show", args.baseline + ":gpu/native/cache-scope.patch"],
            env=dict(env, GIT_NO_LAZY_FETCH="1"), encoding="utf-8")
        baseline = blocker(old, "baseline")
        if "bounds.lookup" in baseline or "index.overlaps" not in baseline:
            raise ValueError("expected a direct-index baseline")
        if require_one(r"^\+    static constexpr unsigned cacheOrderCount=(\d+);$", old) != capacity:
            raise ValueError("incompatible scratch capacities")
        definitions += "\n" + baseline
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=work) as tmp:
        folder = Path(tmp)
        env.update(TMP=tmp, TEMP=tmp, TMPDIR=tmp)
        (folder / "span.inc").write_text(span + "\n", encoding="utf-8")
        (folder / "blocker.inc").write_text(definitions + "\n", encoding="utf-8")
        exe = folder / ("physical.exe" if os.name == "nt" else "physical")
        flags = ["-O2", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                 f"-DCACHE_CAPACITY={capacity}", f"-DHAVE_BASELINE={int(bool(args.baseline))}"]
        if args.sanitize:
            flags += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                      "-fno-omit-frame-pointer"]
        if Path(args.cxx).is_file():
            args.cxx = str(Path(args.cxx).resolve())
            env["PATH"] = str(Path(args.cxx).parent) + os.pathsep + env["PATH"]
        src = Path(__file__).resolve().with_suffix(".cpp")
        subprocess.run([args.cxx, *flags, "-I", tmp, "-I", str(gpu), "-I", str(dep),
                        str(src), "-o", str(exe)], cwd=tmp, env=env, check=True)
        subprocess.run([str(exe)] + (["--bench"] if args.bench else []),
                       cwd=tmp, env=env, check=True)


if __name__ == "__main__":
    main()
