# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Replay worker wake races without an XNU SDK. Optionally compare a pre-change worker."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
NATIVE = HERE.parent / "board/gaokun3/native"


def worker(path):
    source = path.read_text(encoding="utf-8")

    def cut(start, end):
        pos = source.index(start)
        return source[pos:source.index(end, pos)]

    # The status register shares its declaration with attach-only constants.
    code = ("[[maybe_unused]] " + cut("constexpr uint32_t kMsiAddrLo", "bool cfgValid(")
            + cut("void gaokun_wifi_wake_irq()", "void msiDisableDbi()")
            + cut("void msiQuiesce()", "void halt()")
            + cut("void msiIrq(void *)", "int msiAttach()")
            + source[source.index("void msiWait("):])
    for op in ("ld", "sy"):
        barrier = f'__asm__ volatile("dsb {op}" ::: "memory");'
        if code.count(barrier) != 1:
            raise RuntimeError("unexpected MSI barrier layout")
        code = code.replace(barrier, "std::atomic_signal_fence(std::memory_order_seq_cst);")
    return code


def render(src, native):
    template = (HERE / "wifi_worker_wake_host.cpp.in").read_text(encoding="utf-8")
    # Share only the existing platform stubs and the GaokunAthRun.inc
    # inclusion. The idle fixture's replacement msiWait must stay out.
    idle = (native.parents[2] / "tests/wifi_worker_idle_host.cpp").read_text(encoding="utf-8")
    platform = idle[idle.index("int nw_wifi_bss_count()"):idle.index("void reset(bool live,")]
    if 'include "GaokunAthRun.inc"' not in platform or "void msiWait(" in platform:
        raise RuntimeError("unexpected Wi-Fi platform stub layout")
    return template.replace("@WORKER@", worker(src)).replace("@PLATFORM@", platform)


def run(src, native, prior):
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        cpp, exe = tmp / "wake.cpp", tmp / "wake.exe"
        cpp.write_text(render(src, native), encoding="utf-8")
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O2", "-Wall",
                        "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti",
                        "-I", native, cpp, "-o", exe], check=True)
        print("baseline" if prior else "candidate", flush=True)
        subprocess.run([exe] + (["baseline"] if prior else []), check=True, timeout=20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, default=NATIVE, help="directory containing GaokunWifiMsi.h")
    parser.add_argument("--before", type=Path, help="original GaokunAthWorker.inc for A/B replay")
    args = parser.parse_args()
    if args.before:
        run(args.before, args.native, True)
    run(NATIVE / "GaokunAthWorker.inc", args.native, False)
