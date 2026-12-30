#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline paired cacheBlocker regression. No driver build or hardware required."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile


def one(text, pattern):
    hits = re.findall(pattern, text, re.M | re.S)
    if len(hits) != 1:
        raise ValueError(f"review {pattern!r}: {len(hits)} matches")
    return hits[0]


def inject(text, token, suffix):
    if text.count(token) != 1:
        raise ValueError(f"review counter at {token!r}")
    return text.replace(token, token + suffix)


def blocker(patch, name):
    body = one(patch, r"^\+uint32_t NativeAdrenoVm::cacheBlocker\(.*?^\+\}$")
    if any(not line.startswith("+") for line in body.splitlines()):
        raise ValueError("cacheBlocker is no longer a contiguous addition")
    return "\n".join(line[1:] for line in body.splitlines()).replace(
        "NativeAdrenoVm::cacheBlocker(", "NativeAdrenoVm::" + name + "(", 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--adreno", type=Path, help="pinned Adreno740 source")
    parser.add_argument("--work", type=Path, default=Path(tempfile.gettempdir()))
    parser.add_argument("--baseline", required=True, help="full local commit SHA before deferred indexing")
    parser.add_argument("--cxx", default="clang++")
    parser.add_argument("--sanitize", action="store_true", help="check both builds without timing")
    args = parser.parse_args()
    if not re.fullmatch("[0-9a-fA-F]{40}", args.baseline):
        parser.error("expected a full local commit SHA")
    root = args.root.resolve()
    gpu = root / "gpu/native"
    pinned = root / ".build/src/Adreno740"
    if not (pinned / "NativeAdrenoVmAlias.h").is_file():
        pinned = root / ".build/upstream/Adreno740"
    dep = (args.adreno or pinned).resolve()
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    src = Path(__file__).resolve().with_suffix(".cpp")
    cxx = str(Path(args.cxx).resolve()) if Path(args.cxx).is_file() else args.cxx
    with tempfile.TemporaryDirectory(dir=work) as tmp:
        out = Path(tmp)
        env = dict(os.environ, TMP=tmp, TEMP=tmp, TMPDIR=tmp, GIT_NO_LAZY_FETCH="1")
        if Path(cxx).is_file():
            env["PATH"] = str(Path(cxx).parent) + os.pathsep + env["PATH"]

        def run(*cmd):
            subprocess.run(cmd, env=env, cwd=out, check=True)

        def read(file):
            return file.read_text(encoding="utf-8")

        def write(name, text):
            (out / name).write_bytes((text + "\n").encode())

        old = subprocess.check_output(["git", "-C", str(root), "show",
            args.baseline + ":gpu/native/cache-scope.patch"], cwd=out, env=env, encoding="utf-8")
        new = read(gpu / "cache-scope.patch")
        fast = read(gpu / "GaokunVmFastpath.h")
        index = read(dep / "NativeAdrenoVmAlias.h")
        if hashlib.sha256(index.encode()).hexdigest() != "35fe908bd80389a18e395eb3bfdd5a40cb2c133fe6634dbead8d68cf2822eeea":
            raise ValueError("review changed physical index")
        print("baseline", args.baseline, flush=True)
        for name, text in [("cache-scope.patch", new), ("GaokunVmFastpath.h", fast)]:
            print(name, "sha256 (LF)", hashlib.sha256(text.encode()).hexdigest(), flush=True)
        cap = r"^\+    static constexpr unsigned cacheOrderCount=(\d+);$"
        if one(old, cap) != one(new, cap) or "bounds.lookup" in blocker(old, "baseline"):
            raise ValueError("expected a direct index with the same scratch capacity")
        write("blockers.inc", blocker(old, "baseline") + "\n" + blocker(new, "cacheBlocker"))
        write("span.inc", one(read(dep / "NativeAdrenoMemory.h"),
                              r"^struct NativeAdrenoPhysicalSpan \{[^\n]+?\};"))
        packed = read(root / "board/gaokun3/display/GaokunDpuPacked.h")
        fixed = read(gpu / "GaokunFixed.inc")
        write("geometry.inc", "\n".join([
            one(read(gpu / "GaokunA690.h"), r"^constexpr uint64_t ringVa = .*?^constexpr uint64_t scratchVa = [^\n]+"),
            one(read(gpu / "GaokunPlan.cpp"), r"^struct Layout \{.*?^\};$"),
            "namespace rgb {", one(packed, r"^constexpr uint32_t boot=.*?^static_assert\(bytes==[^\n]+"), "}",
            "static void linear(ArmSmmu4KRange *pair) { for(unsigned i=0;i<2;++i)",
            one(fixed, r"pair\[i\]=\{rgb::gpu\(i\),[^\n]+;"), "}",
        ]))
        flags = ["-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-I", tmp,
                 "-I", str(gpu), "-DCAPACITY=" + one(new, cap)]
        write("index.inc", index)
        write("fast.inc", fast)
        # Compile only the fixture methods, with no host runtime or counters.
        run(cxx, *flags, "-target", "arm64-apple-darwin", "-ffreestanding", "-fno-exceptions",
            "-fno-rtti", "-DSTACK_ONLY", "-fstack-usage", "-S", str(src), "-o", "frame.s")
        frames = read(out / "frame.su").splitlines()
        if not all(any(name in row for row in frames) for name in ("baseline", "cacheBlocker")):
            raise ValueError("missing arm64 stack usage")
        print("arm64-apple-darwin static frames (bytes)", flush=True)
        for row in frames:
            print(row.rsplit(":", 1)[-1], flush=True)
        # Report nested calls separately. A tail branch doesn't retain its frame.
        caller = None
        for line in read(out / "frame.s").splitlines():
            if match := re.match(r"^(__Z\w+):", line):
                caller = match[1]
            if caller and (match := re.match(r"^\s+bl\s+(__Z\w+)", line)):
                print("call", caller, "->", match[1], flush=True)
        if args.sanitize:
            flags += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-DNO_TIMING"]
        exe = out / ("fixed.exe" if os.name == "nt" else "fixed")
        run(cxx, *flags, str(src), "-o", str(exe))
        run(str(exe))
        # Count the real loop bodies in a separate executable. Zero-sized
        # DeferredIndex construction is not a sort or a nonempty build.
        index = inject(index, "count_(count) {", " stats.builds += count != 0;")
        index = inject(index, "bool less(uint32_t a,uint32_t b) const {", " ++stats.compares;")
        index = inject(index, "size_t lo=0,hi=count_;", " ++stats.searches;")
        index = inject(index, "while(lo<hi) {", " ++stats.steps;")
        fast = inject(fast, "const auto &s = spans_[i];", " ++stats.visits;")
        fast = inject(fast, "if (probes_++ < 4) {", " ++stats.scans;")
        fast = inject(fast, "order[i] = uint32_t(i);", " ++stats.prepared;")
        write("index.inc", index)
        write("fast.inc", fast)
        run(cxx, *flags, "-DCOUNTED", str(src), "-o", str(exe))
        run(str(exe))


if __name__ == "__main__":
    main()
