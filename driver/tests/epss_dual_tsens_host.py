#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run EPSS with single and dual TSENS maps, both VALID retry settings and a delayed unblank."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--upstream", type=Path, default=HERE.parent, help="tree containing existing fixtures")
parser.add_argument("--compare-native", type=Path, help="unpatched native directory for the negative control")
parser.add_argument("--prior-native", type=Path, help="intermediate candidate for the partial-scan negative control")
parser.add_argument("--verbose", action="store_true")
parser.add_argument("--sanitize", action="store_true")
args = parser.parse_args()
sys.path.insert(0, str(args.upstream / "tests"))
from perf_loop_host import NATIVE, build_fixture


def replay(native, label):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        perf = (native / "GaokunPerf.cpp").read_text(encoding="utf-8")
        marker = "uint32_t value=base[off/4];"
        assert perf.count(marker) == 1
        perf = ("#include <stdint.h>\nuint32_t traceRead(volatile uint32_t *, unsigned);\n" +
                perf.replace(marker,"uint32_t value=traceRead(base,off);"))
        build_fixture(work, perf=perf)
        # Keep the policy's quoted include on the selected Epss header
        # when comparing a sparse patch against a separate source tree.
        if native.resolve() != NATIVE.resolve():
            name = "GaokunEpssPolicy.h"
            folder = native
            if not (folder / name).exists():
                folder = args.compare_native if label == "PRIOR" and args.compare_native else NATIVE
            (work / name).write_bytes((folder / name).read_bytes())
        exe = work / ("dual.exe" if os.name == "nt" else "dual")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([os.environ.get("CXX","clang++"), "-std=c++17", "-O1", "-DGK3_MAIN=1",
                        "-Wall", "-Wextra", "-Werror", *flags, "-I",work, "-I",native, "-I",NATIVE,
                        work / "perf.cpp", HERE / "epss_dual_tsens_host.cpp", "-o",exe],check=True)
        for banks in ("dual", "single", "edges", "edges-pin"):
            for mode in ("once", "retry"):
                r = subprocess.run([exe, banks, mode], text=True, stdout=subprocess.PIPE, timeout=10)
                expected = []
                if label == "BASE":
                    expected = ["FAIL step=0 primary-count"]
                    if banks == "dual":
                        expected += ["FAIL step=1 B-hot", "FAIL step=12 stale-B-republished"]
                    if banks.startswith("edges"):
                        expected += ["FAIL step=0 edge-cap", "FAIL step=3 edge-cap"]
                if label == "PRIOR" and banks.startswith("edges"):
                    expected = [f"FAIL step={n} {reason}" for n in (4, 9, 10, 13, 16)
                                for reason in ("edge-cap", "edge-scheduler")]
                result = 42 if expected else 0
                lines = r.stdout.splitlines()
                failures = [line for line in lines if line.startswith("FAIL ")]
                checks = all(x in failures for x in expected) if label == "BASE" else failures == expected
                steps = [line.split()[0] for line in lines if line.startswith("step=")]
                count = 29 if banks.startswith("edges") else 17
                ok = r.returncode == result and checks and steps == [f"step={n}" for n in range(count)]
                if args.verbose or not ok:
                    print("TRACE", label if ok else "UNEXPECTED", banks, mode, f"exit={r.returncode}", flush=True)
                    print(r.stdout, flush=True)
                if not ok:
                    raise RuntimeError(f"{label} {banks} {mode}: unexpected result {r.returncode}")
                keys = ("step=0 ", "step=4 ", "step=9 ") if banks.startswith("edges") else ("step=1 ", "step=13 ")
                print(label, banks, mode, f"exit={r.returncode}",
                      *(line for line in lines if line.startswith(keys)), flush=True)


if args.compare_native:
    replay(args.compare_native, "BASE")
if args.prior_native:
    replay(args.prior_native, "PRIOR")
replay(HERE.parent / "board/gaokun3/native", "PASS")
