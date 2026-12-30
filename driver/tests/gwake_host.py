# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run on an integrated tree or compare against an unmodified --root with --compare PATCH."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def part(text, begin, end):
    start = text.index(begin)
    return text[start:text.index(end, start)]


def fixture(tmp, root, panel):
    def read(name):
        return (root / name).read_text(encoding="utf8")

    def emit(name, text):
        (tmp / name).write_text(text, encoding="utf8")

    host = read("tests/present_tune_host.cpp")
    buses = read("tests/ubwc4_dpu8_rot_host.cpp")
    stats = read("gpu/native/GaokunStats.inc")
    emit("buses.inc", part(buses, "struct MockMdssBus", "// Unpack canonical"))
    emit("locks.inc", part(host, "struct IOSimpleLock", '#include "wake.inc"'))
    driver = part(host, "uint32_t gk_display_tick", "bool gaokun_display_gate_available")
    assert driver.count("*out=done;") == driver.count("return !queryBusy;") == 1
    emit("driver.inc", driver.replace("*out=done;", "if(readFault)return -1; *out=done;")
         .replace("return !queryBusy;", "if(cancelProbe)native_adreno_disarm_display_watch(); return !queryBusy;"))
    irq = read("board/gaokun3/display/interrupt-wake.patch")
    assert "fenceTimer->setTimeoutUS(directOn?12000:1000)" in irq
    emit("query.inc", stats[:stats.index('extern "C" void gaokun_client_sample')])
    emit("lease.inc", part(panel, "    unsigned held=", "    unsigned fastSrc="))
    emit("entry.inc", panel[panel.rindex('extern "C" int gaokun_live_present'):])
    body = part(host, "namespace nm::live {", "bool timeout;") + part(host, "using Dpu=", "void checkScan()")
    # The original fixture substitutes conversion only. Intercept IOSleep(1)
    # on the outer bus, leaving the dual-link DPU model's own clock alone.
    assert body.count("bool sleepable=true;") == body.count("2560*8,src,42,") == 1
    assert body.count("return sleepable;") == 1
    emit("display.inc", body.replace("bool sleepable=true;", """bool sleepable=true;
        void pause() { if(tracking) sleepOne(); else MockDpuBus::pause(); }""")
         .replace("return sleepable;", "if(tracking && mode==BeforeDemand)releaseOwner(); return sleepable;")
         .replace("2560*8,src,42,", "2560*8,src,ring.tail,"))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=HERE.parent)
    ap.add_argument("--compare", type=Path)
    ap.add_argument("--sanitize", action="store_true")
    ap.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    args = ap.parse_args()
    root = args.root.resolve()
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
    with tempfile.TemporaryDirectory(dir=Path.cwd()) as work:
        tmp = Path(work)
        env = dict(os.environ, TEMP=work, TMP=work, TMPDIR=work)

        def run(*cmd):
            subprocess.run(cmd, check=True, cwd=tmp, env=env, timeout=60)

        for name in ["sys/systm.h", "kern/clock.h", "kern/thread.h", "kern/sched_prim.h",
                     "kern/cpu_data.h", "IOKit/IOLib.h", "IOKit/IOLocks.h"]:
            (tmp / name).parent.mkdir(exist_ok=True)
            (tmp / name).touch()
        rel = Path("gpu/native/GaokunLivePresent.inc")
        (tmp / rel).parent.mkdir(parents=True)
        original = (root / rel).read_bytes()
        (tmp / rel).write_bytes(original)
        reference = None
        for phase in (["base", "patched", "reverse"] if args.compare else ["patched"]):
            baseline = phase != "patched"
            if args.compare and phase != "base":
                opts = ["--reverse"] if phase == "reverse" else []
                run("git", "-c", "core.autocrlf=false", "apply", "--no-index", "--whitespace=error-all", *opts, args.compare.resolve())
                if ((tmp / rel).read_bytes() == original) != baseline:
                    raise RuntimeError(f"unexpected source bytes in {phase}")
            print(f"--- {phase} ---", flush=True)
            fixture(tmp, root, (tmp / rel).read_text(encoding="utf8"))
            exe = tmp / ("gwake.exe" if os.name == "nt" else "gwake")
            run(args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                "-DGK3_MAIN=1", "-DGK3_DISPLAY_IRQ=1", f"-DBASELINE={int(baseline)}", *flags,
                "-I", tmp, "-I", root / "gpu/native", "-I", root / "board/gaokun3/display",
                HERE / "gwake_host.cpp", "-o", exe)
            output = subprocess.check_output([exe], cwd=tmp, env=env, timeout=30)
            print(output.decode().rstrip(), flush=True)
            if phase == "base":
                reference = output
            if phase == "reverse":
                if reference != output:
                    raise RuntimeError("reverted replay differs from unpatched control")
                print("reverse: original source and deterministic replay byte-identical")


if __name__ == "__main__":
    main()
