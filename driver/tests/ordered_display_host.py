# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay the display scheduler. Use --baseline 0fed9fd for the control run."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def part(source, begin, end):
    at = source.index(begin)
    return source[at:source.index(end, at)]


def run(args):
    def source(name):
        if args.baseline:
            return subprocess.check_output(
                ["git", "show", f"{args.baseline}:{name}"], cwd=ROOT, encoding="utf8")
        return (ROOT / name).read_text(encoding="utf8")

    panel = source("gpu/native/GaokunLivePresent.inc")
    desktop = source("gpu/native/GaokunDesktop.cpp")
    buses = source("tests/ubwc4_dpu8_rot_host.cpp")
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        for name in ("kern/clock.h", "kern/thread.h", "kern/sched_prim.h", "kern/cpu_data.h",
                     "IOKit/IOLib.h", "sys/systm.h"):
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        for name in ("GaokunCache.h", "GaokunPresentProof.h", "GaokunWait.inc"):
            (tmp / name).write_text(source("gpu/native/" + name), encoding="utf8")
        for name, body in {
            "buses.inc": part(buses, "struct MockMdssBus", "// Unpack canonical"),
            "panel.inc": part(panel, "    uint64_t pendingHandle=", "    bool convert("),
            "capture.inc": part(panel, 'extern "C" void gaokun_capture_scan(uint32_t target)', '#endif') +
                           part(panel, 'extern "C" void gaokun_live_before_unmap(const void *vm',
                                'extern "C" int gaokun_live_present('),
            "present.inc": panel[panel.rindex('extern "C" int gaokun_live_present'):
                                 panel.index("#if GK3_MAIN || defined(GK3_PACKED_TEST)\n// Reuse")],
            "return.inc": panel[panel.index("#if GK3_MAIN || defined(GK3_PACKED_TEST)\n// Reuse"):],
            "submit.inc": part(desktop, "bool rotationReads(const void *vm,uint64_t handle) {",
                               "static unsigned reasons["),
        }.items():
            (tmp / name).write_text(body, encoding="utf8")
        exe = tmp / ("ordered.exe" if os.name == "nt" else "ordered")
        flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-pthread", "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=0", f"-DBASELINE={int(bool(args.baseline))}",
                        *flags, "-I", tmp, "-I", ROOT / "board/gaokun3/display",
                        Path(__file__).with_suffix(".cpp"), "-o", exe], check=True, timeout=60)
        subprocess.run([exe], check=True, timeout=20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--baseline")
    parser.add_argument("--sanitize", action="store_true")
    run(parser.parse_args())
