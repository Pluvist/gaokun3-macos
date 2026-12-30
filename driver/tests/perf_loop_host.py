#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the EPSS worker with mock XNU calls: python -B tests/perf_loop_host.py [--sanitize]."""
import argparse
import ast
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
NATIVE = ROOT / "board/gaokun3/native"


def build_fixture(work, *, perf=None):
    # Reuse the existing XNU stubs and fake LUTs without importing the Linux
    # installer modules at the top level of test_epss_integration.py.
    tree = ast.parse((ROOT / "tests/test_epss_integration.py").read_text(encoding="utf-8"))
    headers, = (ast.literal_eval(node.value) for node in tree.body
                if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
                and node.targets[0].id == "PERF_STUB_HEADERS")
    harness, = (node.value for node in ast.walk(tree) if isinstance(node, ast.Constant)
                and isinstance(node.value, str) and "static void initMockHardware()" in node.value)
    # Inject work during property publication, between decision and wait.
    platform = "IOKit/IOPlatformExpert.h"
    headers[platform] = "void mock_perf_published();\n" + headers[platform].replace(
        "lastEpssProp = v->val;", "{ lastEpssProp = v->val; mock_perf_published(); }")
    for name, source in headers.items():
        path = work / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(source, encoding="utf-8")
    (work / "perf_fixture.inc").write_text(harness, encoding="utf-8")
    if perf is None:
        perf = (NATIVE / "GaokunPerf.cpp").read_text(encoding="utf-8")
    for barrier, order in (("ld", "ACQUIRE"), ("sy", "SEQ_CST")):
        perf = perf.replace(f'__asm__ volatile("dsb {barrier}" ::: "memory");',
                            f"__atomic_thread_fence(__ATOMIC_{order});")
    (work / "perf.cpp").write_text(perf, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        build_fixture(work)
        exe = work / ("perf.exe" if os.name == "nt" else "perf")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        # The 26C62 kernel selects gnu++2b. A C++17-only probe misses
        # deprecated volatile return types instantiated for display counters.
        if "clang" in Path(args.cxx).name:
            subprocess.run([args.cxx, "-std=gnu++2b", "-DGK3_MAIN=1", "-Werror=deprecated-volatile",
                            "-I", work, "-I", NATIVE, "-fsyntax-only", work / "perf.cpp"], check=True)
        subprocess.run([args.cxx, "-std=c++17", "-O1", "-DGK3_MAIN=1", "-Wall", "-Wextra",
                        *flags, "-I", work, "-I", NATIVE, work / "perf.cpp",
                        ROOT / "tests/perf_loop_host.cpp", "-o", exe], check=True)
        for scenario in ("existing", "profile", "pin", "frozen", "failed", "short",
                         "blank-load", "blank-failed", "wake-short", "cpu-join",
                         "media", "zero", "cap", "rate", "round", "reset", "gap",
                         "fresh-input", "stale-input", "fresh-frame", "stale-frame", "long-gap",
                         "burst-release", "yield-recovery", "mixed60", "mixed120"):
            subprocess.run([exe, scenario], check=True, timeout=10)
            print(f"PASS EPSS worker {scenario}", flush=True)
