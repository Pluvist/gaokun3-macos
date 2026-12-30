# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run on a patched tree, or compare an unmodified tree with --compare PATCH."""
import argparse
import ast
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--root", type=Path, default=HERE.parent)
parser.add_argument("--compare", type=Path)
parser.add_argument("--sanitize", action="store_true")
parser.add_argument("--cxx", default="clang++")
args = parser.parse_args()
root = args.root.resolve()


def run(*cmd, **kwargs):
    subprocess.run(cmd, check=True, timeout=45, **kwargs)


def fixture(tmp, panel):
    # Reuse upstream's actual mock buses, entry point and lease. The conversion
    # stub exposes the foreign submit race before posting a real Scanout slot.
    def part(text, first, last):
        offset = text.index(first)
        return text[offset:text.index(last, offset)]

    def emit(name, contents):
        (tmp / name).write_text(contents, encoding="utf8")

    test = (root / "tests/present_tune_host.cpp").read_text(encoding="utf8")
    buses = (root / "tests/ubwc4_dpu8_rot_host.cpp").read_text(encoding="utf8")
    stats = (root / "gpu/native/GaokunStats.inc").read_text(encoding="utf8")
    scale = (root / "board/gaokun3/display/GaokunScale.h").read_text(encoding="utf8")
    emit("scale.inc", part(scale, "namespace gkpanel {", "struct Rect") + "}\n")
    emit("locks.inc", part(test, "struct IOSimpleLock", '#include "wake.inc"'))
    driver = part(test, "uint32_t gk_display_tick", "void gaokun_rotation_wake(uint32_t *word) {")
    emit("driver.inc", driver.replace("queries,wakes,done,captures", "queries,done,captures"))
    emit("query.inc", part(stats, '#include "GaokunFence.h"', "// Live rotation") +
         part(stats, 'extern "C" bool native_adreno_fences(uint32_t *,uint32_t *);',
              'extern "C" void gaokun_client_sample'))
    emit("buses.inc", part(buses, "struct MockMdssBus", "// Unpack canonical"))
    emit("lease.inc", part(panel, "    unsigned held=", "    unsigned fastSrc="))
    emit("entry.inc", panel[panel.rindex('extern "C" int gaokun_live_present'):])
    body = part(test, "namespace nm::live {", "bool timeout;") + part(test, "using Dpu=", "void checkScan()")
    assert body.count("if(!ubwcScan.acquireFlagIova") == body.count("2560*8,src,42,") == 1
    emit("display.inc", body.replace("2560*8,src,42,", "2560*8,src,target,")
         .replace("const uint8_t *,uint32_t,", "const uint8_t *,uint32_t fence,")
         .replace("if(!ubwcScan.acquireFlagIova", "contend(fence);\n        if(!ubwcScan.acquireFlagIova"))


def build(tmp, baseline):
    gpu = tmp / "gpu/native"
    panel = (gpu / "GaokunLivePresent.inc").read_text(encoding="utf8")
    fixture(tmp, panel)
    start = panel.index("gkproof::retake(")
    (tmp / "retake.inc").write_text(panel[start:panel.index(")) {", start) + 1], encoding="utf8")
    tree = ast.parse((root / "tools/_lib/desktop_gpu.py").read_text(encoding="utf8"))
    guard, = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant)
              and isinstance(n.value, str) and "if(method!=NativeAdrenoMethodWaitFence &&" in n.value
              and "gaokun_wait_rotation(&gaokun_scan_waiter" in n.value]
    (tmp / "yield.inc").write_text(guard, encoding="utf8")
    exe = tmp / ("test.exe" if os.name == "nt" else "test")
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
    run(args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
        "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=1", f"-DBASELINE={int(baseline)}", *flags,
        "-I", tmp, "-I", gpu, "-I", root / "gpu/native",
        "-I", root / "board/gaokun3/display", HERE / "fpace_host.cpp", "-o", exe)
    run(exe)


with tempfile.TemporaryDirectory() as directory:
    tmp = Path(directory)
    for name in ["sys/systm.h", "kern/clock.h", "kern/thread.h", "kern/sched_prim.h", "kern/cpu_data.h",
                 "IOKit/IOLib.h", "IOKit/IOLocks.h"]:
        (tmp / name).parent.mkdir(exist_ok=True)
        (tmp / name).touch()
    gpu = tmp / "gpu/native"
    gpu.mkdir(parents=True)
    for name in ["GaokunWait.inc", "GaokunLivePresent.inc", "GaokunDisplayWake.inc",
                 "GaokunPresentProof.h"]:
        shutil.copyfile(root / "gpu/native" / name, gpu / name)
    if args.compare:
        build(tmp, True)
        patch = shutil.which("patch") or "C:/Program Files/Git/usr/bin/patch.exe"
        run(patch, "--batch", "--fuzz=0", "-p1", cwd=tmp, input=args.compare.read_bytes())
    build(tmp, False)
    run(args.cxx, "-std=c++17", "-target", "arm64e-apple-macos", "-ffreestanding",
        "-fsyntax-only", "-x", "c++-header", gpu / "GaokunPresentProof.h")
