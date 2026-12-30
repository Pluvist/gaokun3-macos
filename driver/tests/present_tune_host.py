# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run with python -B tests/present_tune_host.py [--baseline a8e3124] [--cxx clang++]."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def run(cxx, baseline, sanitize):
    def source(name):
        if baseline:
            return subprocess.check_output(
                ["git", "show", f"{baseline}:{name}"], cwd=ROOT, encoding="utf-8"
            )
        return (ROOT / name).read_text(encoding="utf-8")

    # Exercise the production entry points without the XNU VM / ring. Reuse
    # the dual-INTF register fixture without pulling in Mesa's pixel encoder.
    panel = source("gpu/native/GaokunLivePresent.inc")
    stats = source("gpu/native/GaokunStats.inc")
    buses = source("tests/ubwc4_dpu8_rot_host.cpp")
    with tempfile.TemporaryDirectory() as work:
        tmp = Path(work)
        (tmp / "IOKit").mkdir()
        (tmp / "IOKit/IOLocks.h").touch()  # Lock assertions live in the harness.
        for name, data in {
            "buses.inc": buses[buses.index("struct MockMdssBus"):buses.index("// Unpack canonical")],
            "lease.inc": panel[panel.index("    unsigned held="):panel.index("    unsigned fastSrc=")],
            "entry.inc": panel[panel.rindex('extern "C" int gaokun_live_present'):],
            "wake.inc": source("gpu/native/GaokunDisplayWake.inc"),
            "query.inc": stats[:stats.index('extern "C" void gaokun_client_sample')],
        }.items():
            (tmp / name).write_text(data, encoding="utf-8")
        out = tmp / "present_tune.exe"
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if sanitize else []
        subprocess.run([cxx, "-std=c++17", "-O2", "-pthread", "-Wall", "-Wextra", "-Werror", *flags,
                        "-I", tmp, "-I", ROOT / "gpu/native", f"-DBASELINE={int(bool(baseline))}",
                        ROOT / "tests/present_tune_host.cpp", "-o", out], check=True)
        env = os.environ.copy()
        if os.name == "nt" and Path(cxx).is_file():
            # LLVM-MinGW installs its runtime DLLs alongside the compiler.
            env["PATH"] = str(Path(cxx).resolve().parent) + os.pathsep + env["PATH"]
        subprocess.run([out], check=True, env=env, timeout=20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", help="Compare the original panel and wake code at this revision")
    parser.add_argument("--cxx", default="clang++")
    parser.add_argument("--sanitize", action="store_true", help="Enable AddressSanitizer and UBSan")
    args = parser.parse_args()
    run(args.cxx, args.baseline, args.sanitize)
