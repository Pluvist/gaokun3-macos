#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run live frame callbacks inside an actual 512-slice A690 maintenance job."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


def part(text, start, stop):
    pos = text.index(start)
    return text[pos:text.index(stop, pos)]


def replace_one(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"expected one occurrence of {old!r}")
    return text.replace(old, new)


def run(args):
    root = args.root.resolve()
    gpu = root / "gpu/native"
    board = root / "board/gaokun3"
    display = board / "display"
    src = args.src.resolve() / "Adreno650"

    def read(path):
        return path.read_text(encoding="utf-8")

    def additions(name):
        return "\n".join(s[1:] for s in read(display / name).splitlines() if s.startswith("+"))

    with tempfile.TemporaryDirectory(prefix="gaokun-frame-") as folder:
        work = Path(folder)

        def emit(name, text):
            (work / name).write_bytes((text.rstrip() + "\n").encode())

        # Reuse the real pool and the replay's lock, worker and barrier controls.
        replay = read(root / "tests/gaokun_parallel_replay.cpp")
        emit("host.inc", part(replay, "#include <atomic>", "struct Batch {"))
        pool = read(board / "native/GaokunParallel.cpp")
        pool = "\n".join(s for s in pool.splitlines() if not s.startswith("#include "))
        emit("pool.inc", replace_one(pool, '__asm__ volatile("dsb sy" ::: "memory");', "hostBarrier();"))
        names = ("NativeAdrenoMemory.cpp", "NativeAdrenoCpu.cpp")
        for name in names:
            (work / name).write_bytes(read(src / name).encode())
        for patch in ("a690-host16k.patch", "parallel-cache.patch"):
            subprocess.run(["git", "-c", "core.autocrlf=false", "apply", "--no-index",
                            *("--include=" + name for name in names), "-"], cwd=work,
                           input=read(gpu / patch).encode(), check=True, timeout=15)
        header = read(src / "NativeAdrenoMemory.h")
        emit("types.inc", "\n".join(s for s in header.splitlines() if s.startswith(
            ("struct NativeAdrenoPhysicalSpan ", "enum NativeAdrenoCacheOperation "))))
        emit("cache.inc", part(read(work / names[0]), "IOReturn NativeAdrenoMemory::maintainImported(",
                               "\n}") + "\n}")
        # Keep the physical loop, its 64-page preemption windows and all barrier sites.
        cpu = part(read(work / names[1]), "IOReturn NativeAdrenoMaintainPhysicalPages(", "\n}") + "\n}"
        cpu = replace_one(cpu, '__asm__ volatile("mrs %0, ctr_el0":"=r"(ctr));', "ctr=4u<<16;")
        for insn, op in (("cvac", "Clean"), ("civac", "CleanInvalidate"), ("ivac", "Invalidate")):
            cpu = replace_one(cpu, f'__asm__ volatile("dc {insn}, %0"::"r"(address):"memory");',
                              f"hostLine(address,NativeAdreno{op});")
        barrier = '__asm__ volatile("dsb sy":::"memory");'
        if cpu.count(barrier) != 3:
            raise ValueError("unexpected physical barrier sites")
        emit("physical.inc", cpu.replace(barrier, "runBarrier();"))
        emit("flush.inc", part(additions("parallel-present.patch"), "        constexpr uint64_t chunk=",
                               "        if(!landscapeGop(video)") +
             part(additions("live-rotate.patch"), "        bool maintained=", "        const bool packed8="))
        rotate = read(gpu / "GaokunLiveRotate.h")
        emit("acquire.inc", part(rotate, "    const uint32_t *acquire(bool parallel)", "\n};"))
        exe = work / ("frame.exe" if os.name == "nt" else "frame")
        opts = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitize else []
        subprocess.run([args.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        *opts, "-I", work, "-I", gpu, "-I", display, Path(__file__).resolve().with_suffix(".cpp"),
                        "-o", exe], cwd=work, check=True, timeout=90)
        for workers in (1, 2, 3):
            for stride in (1, 259, 64):  # 64 injects one worker-side alias failure.
                subprocess.run([exe, str(workers), str(stride)], cwd=work, check=True, timeout=20)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--src", type=Path, required=True, help="parent of pinned Adreno650")
    parser.add_argument("--cxx", default=os.environ.get("CXX", "clang++"))
    parser.add_argument("--sanitize", action="store_true")
    run(parser.parse_args())
