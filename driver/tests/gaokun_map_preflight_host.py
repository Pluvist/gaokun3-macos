#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline A690 map regression. Build only the VM methods under test."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile


def one(source, pattern):
    found = re.findall(pattern, source, re.M | re.S)
    if len(found) != 1:
        raise ValueError(f"expected one match for {pattern}, got {len(found)}")
    return found[0]


def method(source, name):
    return one(source, rf"^[^\n]*?\b{re.escape(name)}\([^\n]*.*?^\}}$")


def read(path):
    return path.read_text(encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--src", required=True, type=Path, help="parent of Adreno650 and Adreno740")
    parser.add_argument("--work", type=Path, default=Path(tempfile.gettempdir()))
    parser.add_argument("--patch", type=Path, help="override cache-scope.patch")
    parser.add_argument("--cxx", default="clang++")
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    gpu = args.root.resolve() / "gpu/native"
    dep = args.src.resolve() / "Adreno650"
    ref = args.src.resolve() / "Adreno740"
    patch = (args.patch or gpu / "cache-scope.patch").resolve()
    # Stable desktop_gpu.py stages the 650 VM, not the optional A740 port.
    vm = read(dep / "NativeAdrenoVm.cpp")
    if hashlib.sha256(vm.encode()).hexdigest() != "8bfebd75a35a9f6f5421f5333a2575754034d60173ca5c3c30b5afa9c5880424":
        raise ValueError("review Adreno650 01db67e0 VM changes first")
    alias = "NativeAdrenoVmAlias.h"
    if read(dep / alias) != read(ref / alias):
        raise ValueError("Adreno650 and Adreno740 physical indexes differ")
    span = r"^struct NativeAdrenoPhysicalSpan \{[^\n]+?\};"
    decl = one(read(dep / "NativeAdrenoMemory.h"), span)
    if decl != one(read(ref / "NativeAdrenoMemory.h"), span):
        raise ValueError("physical span type changed")
    # Same table-provider substitution as desktop_gpu.core; no SMMU access.
    start = vm.index("if(r.arena && overlap(span.physical,span.bytes,")
    end = vm.index("return kIOReturnBadArgument;", start)
    vm = vm[:start] + "if(r.arena && r.tables->overlaps(span.physical,span.bytes))" + vm[end:]
    # Mirror the stable unmap callback. The host callback never retires jobs.
    veto = "    if(record->jobs)return kIOReturnBusy;"
    if vm.count(veto) != 1:
        raise ValueError("review unmap veto")
    vm = vm.replace(veto, "    if(record->jobs)gaokun_live_before_unmap(this,handle);\n" + veto)
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=work) as tmp:
        env = dict(os.environ, TMP=tmp, TEMP=tmp, TMPDIR=tmp, GIT_NO_LAZY_FETCH="1")
        folder = Path(tmp)
        staged = folder / "NativeAdrenoVm.cpp"
        staged.write_bytes(vm.encode())
        for path in [patch, gpu / "coherence.patch", gpu / "wc-frames.patch",
                     gpu / "reference-set.patch", gpu / "ro-cache-skip.patch"]:
            subprocess.run(["git", "apply", "--no-index", "--include=NativeAdrenoVm.cpp", str(path)],
                           check=True, cwd=tmp, env=env)
        vm = read(staged)
        methods = [vm[vm.index("static bool overlap("):vm.index("static bool validBinding(")]]
        methods += [method(vm, "NativeAdrenoVm::" + name) for name in
                    ["rangeAt", "insert", "erase", "handleAt", "preflight", "exclusivePages",
                     "cacheScopedReady", "mappingIsolated", "handleIsolated", "cacheBlocker",
                     "markAliasedTainted", "map", "unmap"]]
        fixed = read(gpu / "GaokunFixed.inc")
        methods += [method(fixed, "NativeAdrenoVm::" + name) for name in ("installCp", "removeCp")]
        (folder / "vm.inc").write_bytes(("\n".join(methods) + "\n").encode())
        # Count actual loop iterations, including early exits and calls from
        # other sites. Keep the VM bodies and the physical index unchanged.
        fast = read(gpu / "GaokunVmFastpath.h")
        needle = "if (!validPhysicalRange(spans[i].physical, spans[i].bytes)) return false;"
        if fast.count(needle) != 1 or needle not in method(fast, "validPhysicalSpans"):
            raise ValueError("review no-peer loop instrumentation")
        counted = fast.replace(needle, "if ((++::validated, !validPhysicalRange(spans[i].physical, spans[i].bytes))) return false;")
        (folder / "instrumented_fastpath.h").write_bytes(counted.encode())
        count = one(read(dep / "NativeAdrenoVm.h"), r"^    size_t spanCount\(\) const \{[^\n]+\}")
        cap = one(read(patch), r"^\+    static constexpr unsigned cacheOrderCount=(\d+);$")
        (folder / "vm_count.inc").write_bytes((count + "\n").encode())
        (folder / "span.inc").write_bytes((decl + "\n").encode())
        cxx = args.cxx
        if Path(cxx).is_file():
            cxx = str(Path(cxx).resolve())
            env["PATH"] = str(Path(cxx).parent) + os.pathsep + env["PATH"]
        exe = folder / ("map.exe" if os.name == "nt" else "map")
        flags = ["-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                 f"-DCACHE_CAPACITY={cap}"]
        if args.sanitize:
            flags += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        print("cache-scope sha256", hashlib.sha256(patch.read_bytes()).hexdigest(), flush=True)
        subprocess.run([cxx, *flags, "-I", tmp, "-I", str(gpu), "-I", str(ref),
                        str(Path(__file__).resolve().with_suffix(".cpp")), "-o", str(exe)],
                       check=True, cwd=tmp, env=env)
        subprocess.run([str(exe)], check=True, cwd=tmp, env=env)


if __name__ == "__main__":
    main()
