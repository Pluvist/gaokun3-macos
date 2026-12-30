#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the dispatch patch offline, or the full stable stack with --source."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DISPLAY = ROOT / "board/gaokun3/display"
GOP = ROOT / ".build/src/UniXNU/drivers/GopFramebuffer/NativeLegacyDisplay.cpp"
PATCHES = ("scale", "landscape", "producer-fence", "hw-color", "parallel-present",
           "gpu-fence", "frame-trace", "interrupt-wake", "live-rotate", "swap-dispatch")


def exercise(source, display):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        if source:
            cpp = work / "NativeLegacyDisplay.cpp"
            cpp.write_bytes(source.read_bytes().replace(b"\r\n", b"\n"))
            for name in PATCHES:
                subprocess.run(["git", "apply", "--no-index", display / (name + ".patch")],
                               cwd=work, check=True)
            driver = cpp.read_text(encoding="utf8")
        else:
            # A clean tree has no external GopFramebuffer checkout. Compile
            # the added lines and context with a minimal family loop below.
            patch = (display / "swap-dispatch.patch").read_text(encoding="utf8")
            driver = "\n".join(line[1:] for line in patch.splitlines()
                               if line.startswith((" ", "+")) and not line.startswith("+++"))

        def part(start, stop):
            begin = driver.index(start)
            return driver[begin:driver.index(stop, begin)]

        if source:
            kick = part("    bool kicking=false,rekick=false;", "    static unsigned scaleFor(")
        else:
            kick = ("    bool kicking=false,rekick=false;\n"
                    "    void kickSwapQueue() override { syncPanelRate(false);\n"
                    + part("        armVsync();", "        kicking=true;")
                    + "        kicking=true; do {rekick=false; kickOnce(); gpuBypass=false;}\n"
                    "        while(rekick && !transferred); kicking=false;\n    }\n")
        if driver.count("dispatchSwap.cancel();") != 2:
            raise SystemExit("missing revoke or swap timeout cancellation")
        # Exclude unrelated producer fence handling and actual transfers.
        (work / "dispatch.inc").write_text(
            part("    gkswap::Dispatch dispatchSwap;", "        if(!fenceFor && !stagedRequest")
            + "    }\n" + kick, encoding="utf8")
        exe = work / "eswap.exe"
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-pthread",
                        "-Wall", "-Wextra", "-Werror", *shlex.split(os.getenv("CXXFLAGS", "")),
                        "-UNDEBUG", "-I", work, "-I", display, Path(__file__).with_suffix(".cpp"),
                        "-o", exe], check=True)
        return subprocess.check_output([exe], timeout=20, text=True).strip()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=GOP if GOP.is_file() else None,
                        help="unmodified NativeLegacyDisplay.cpp from kernel pin 2bb3503f0")
    parser.add_argument("--baseline", type=Path, help="optional bb4eecf board/gaokun3/display")
    args = parser.parse_args()
    print("full stable stack" if args.source else "dispatch patch with host family loop")
    if args.baseline:
        baseline = exercise(args.source, args.baseline.resolve())
        print("baseline", baseline)
        if baseline != "burst probes=1024 clocks=1024 active clocks=1024 empty clocks=1024":
            raise SystemExit("bb4eecf counterexample did not reproduce")
    counts = exercise(args.source, DISPLAY)
    print("current ", counts)
    if counts != "burst probes=1 clocks=1 active clocks=0 empty clocks=0":
        raise SystemExit("redundant dispatch checks or timestamps")
