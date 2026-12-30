#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Offline HX -> SPI routing -> native HID interleaved with the real pen worker."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

HERE = Path(__file__).resolve().parent


def cut(src, start, stop):
    if src.count(start) != 1:
        raise ValueError(f"ambiguous source marker {start!r}")
    first = src.index(start)
    return src[first:src.index(stop, first)]


def replace(src, old, new):
    if src.count(old) != 1:
        raise ValueError(f"ambiguous host hook {old!r}")
    return src.replace(old, new)


def generate(root, native, work, touch):
    def put(name, data):
        (work / name).write_text(data, encoding="utf-8")

    def test(name):
        return (root / "tests" / name).read_text(encoding="utf-8")

    src = (native / "GaokunPen.inc").read_text(encoding="utf-8")
    # Same production sections as test_pen_dispatch.py. Keep the worker intact.
    put("pen_state.inc", cut(src, "struct __attribute__((packed)) PenHidReport",
                             "constexpr uint8_t kPenReportDescriptor")
        + cut(src, "static IOLock *gLock =", "} // namespace\n} // namespace ego_pen\n\n// System-wide"))
    put("pen_worker.inc", cut(src, "void setState(State value)", "int sysctlFrame SYSCTL_HANDLER_ARGS"))
    put("pen_emit.inc", cut(src, "    bool emit(const ego_pen::PenHidReport &r)", "    void reportIrqStats("))
    put("pen_stream.inc", cut(src, "int sysctlStream SYSCTL_HANDLER_ARGS",
                              "SYSCTL_PROC(_kern, OID_AUTO, gaokun_pen_stream,"))
    put("pen_if0.inc", src[src.index('extern "C" void gaokun_pen_report('):])
    put("snapshot.inc", cut(src, "#define EGO_PEN_HAS_PALM_SNAPSHOT", "inline bool palmActive()"))
    board = (native / "GaokunBoardHid.cpp").read_text(encoding="utf-8")
    put("disconnect.inc", cut(board, "bool penOnline=false;", "#endif"))
    # Host memory needs no AArch64 DMA barrier.
    put("complete.inc", replace(cut(board, "    void pressureOffline()", "    void releaseCover("),
                                '__asm__ volatile("dmb oshld" ::: "memory");', ""))
    host = cut(test("pen_dispatch_host.cpp"), '#include "GaokunPenProtocol.h"', "static Scan diagonal(")
    host = replace(host, cut(host, "static struct { bool ready; } gTouch;", "namespace ego_pen {"), "")
    host = replace(host, "gaokun_pen_report(bytes,", "usbReport(bytes,")
    host = replace(host, "assert(!lockDepth); advance();", "assert(!lockDepth); interleave(); advance();")
    host = replace(host, "if (!(scan.actions & DuringRead)) updateIF0();",
                   "gCtrl.flags |= kCtrlPalmReject;\n    if (!(scan.actions & DuringRead)) updateIF0();")
    put("pen_host.inc", host + "\n} // anonymous\n#include \"snapshot.inc\"\n} // ego_pen\n")

    spi = touch.read_text(encoding="utf-8")
    put("dispatch.inc", cut(spi, "bool flushRelease() {", "\n};"))
    put("route.inc", cut(spi, "bool routed=count!=0;", "active=routed;") + "active=routed;")
    hx = test("himax_digitizer_replay.cpp")
    put("sensor.inc", cut(hx, "struct OSString {", "struct Point {"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=HERE.parent)
    parser.add_argument("--override", type=Path, help="overlay containing native sources under test")
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    root = args.root.resolve()
    native = root / "board/gaokun3/native"
    overlay = args.override.resolve() if args.override else native
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(root / "tests"), str(root / "tools/_lib")]
    from himax_digitizer_replay import cached
    import native_touch
    native_touch.X = root / ".build"
    with tempfile.TemporaryDirectory(prefix="pen-hx-") as name:
        work = Path(name)
        with patch.object(native_touch, "pinned", cached):
            native_touch.himax_tracker(work)
            native_touch.digitizer(work)
        generate(root, native, work, overlay / "GaokunTouch.cpp")
        # Keep the master's quoted include next to the same frame header.
        for file in ("HimaxFrame.c", "HimaxFrame.h", "GaokunPenMaster.h"):
            source = (native if file == "GaokunPenMaster.h" else overlay) / "Himax" / file
            (work / file).write_bytes(source.read_bytes())
        flags = ["-O1", "-Wall", "-Wextra", "-Werror", "-UNDEBUG", "-DGK3_MAIN=1", "-DGK3_NATIVE_TOUCH=1", "-DGK3_SPI=1",
                 "-I", work, "-I", overlay, "-I", overlay / "Himax", "-I", native, "-I", native / "Himax"]
        if args.sanitize:
            flags += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        objects = []
        for src in [work / "hx-algo.c", work / "HimaxFrame.c"]:
            obj = work / (src.stem + ".o")
            subprocess.run([os.environ.get("CC", "clang"), "-std=gnu11", *flags,
                            "-c", src, "-o", obj], check=True)
            objects.append(obj)
        exe = work / "handoff.exe"
        subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", *flags,
                        HERE / "himax_pen_interleave.cpp", *objects, "-o", exe], check=True)
        subprocess.run([exe], check=True, timeout=45)


if __name__ == "__main__":
    main()
